/* Rev F walking code, shared by both robots (robot_claw.c / robot_walker.c hold what differs).
 * Console lines without a leading ~ come here. Written 2026-12-26 before any rev F hardware existed: run on the desk simulator only.
 *
 * Servo IDs: leg number (1 front left, 2 front right, 3 rear left, 4 rear right) times ten, plus 1 hip, 2 knee, 3 ankle: 11 12 13, 21 22 23, ...
 * Servo position = 2048 + sign x (angle - assembly angle - trim) x 4096/360. Signs and trims are set with "cal" and kept in flash. */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "hw.h"
#include "robot.h"

#define TICK_MS   33                  /* goal positions go out 30 times a second (a 12-servo update takes 8 ms at 57600 baud) */
#define CPD       (4096.f / 360.f)
#define JOINT_DPS 400.f              /* fastest a joint is asked to turn while walking (XL330-M288 with no load: 618 deg/s at 5 V) */
#define A_TORQUE  64
#define A_PROFVEL 112
#define A_CURRENT 126
#define A_POS     132
#define A_VOLT    144
#define A_TEMP    146
#define A_HWERR   70

typedef struct { uint32_t magic; int8_t sign[4][3]; float trim[4][3]; uint16_t claw_us[2][2]; } cal_t;
#define CAL_MAGIC 0x52464331u         /* "RFC1" */
static cal_t cal;
static walk_t wk;
static float  q[4][3];                /* the joint angles being commanded */
static float  from[4][3], to[4][3]; static uint32_t glide_t0, glide_ms;   /* a timed move in joint space */
static uint8_t live, gliding, walking, walk_valid, pending, present[4][3];
static float pend[3];
static uint32_t last_tick, bad_ticks;
static char line[64]; static uint8_t len;
#ifdef ROBOT_NAME
const char app_build[] = ROBOT_NAME;
#else
const char app_build[] = "?";
#endif

static void say(const char *fmt, ...)
{
  char b[256]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  if (n > (int)sizeof b - 1) n = sizeof b - 1;
  if (n > 0) con_write(b, (uint32_t)n);
}
static uint8_t sid(int leg, int j) { return (uint8_t)((leg + 1) * 10 + j + 1); }
static int32_t to_pos(int leg, int j, float a) { return (int32_t)lroundf(2048.f + cal.sign[leg][j] * (a - ROBOT.zero[j] - cal.trim[leg][j]) * CPD); }
static float   to_deg(int leg, int j, int32_t p) { return ROBOT.zero[j] + cal.trim[leg][j] + cal.sign[leg][j] * (float)(p - 2048) / CPD; }
static void wait_ms(uint32_t ms) { for (uint32_t t = hw_ms(); hw_ms() - t < ms; ) hw_idle(); }

static void cal_default(void)
{
  cal.magic = CAL_MAGIC;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) { cal.sign[i][j] = ROBOT.sign[i][j]; cal.trim[i][j] = 0; }
  for (int s = 0; s < 2; s++) { cal.claw_us[s][0] = 1100; cal.claw_us[s][1] = 1900; }
}

static void send(void)
{
  uint8_t id[12]; int32_t p[12]; uint8_t n = 0;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) if (present[i][j]) { id[n] = sid(i, j); p[n++] = to_pos(i, j, q[i][j]); }
  dxl_goal(id, p, n);
}
static void glide(float target[4][3], uint32_t ms)
{
  memcpy(from, q, sizeof q); memcpy(to, target, sizeof to); glide_t0 = hw_ms(); glide_ms = ms; gliding = 1; walking = 0; walk_valid = 0; pending = 0;
}
static void stand_pose(float t[4][3])
{
  for (int i = 0; i < 4; i++)
  {
    float p[3]; walk_home(&wk, i, p); p[2] = -wk.height;
    if (kin_ik(i, p, t[i]) || !kin_ok(i, t[i])) memcpy(t[i], ROBOT.stand, sizeof t[i]);
  }
}

static void walk_start(void)
{
  float h = wk.height, st = wk.stance, sp = wk.step, r = wk.rate; const gait_t *g = wk.g;
  walk_reset(&wk); wk.height = wk.h = h; wk.stance = st; wk.step = sp; wk.rate = r; wk.g = g;
  for (int i = 0; i < 4; i++) { walk_home(&wk, i, wk.feet[i]); wk.feet[i][2] = 0; }
  walk_valid = 1; walking = 1; gliding = 0; bad_ticks = 0;
}

void app_servos_off(void)
{
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) if (present[i][j]) dxl_write(sid(i, j), A_TORQUE, 1, 0);
  for (uint8_t c = 0; c < 3; c++) hw_tool_pwm(c, 0);
  hw_tool_power(0);
  live = gliding = walking = walk_valid = pending = 0;
}
uint8_t app_servos_live(void) { return live; }

/* Power the legs, find the servos, read where every joint is, then move slowly from there to the stand. */
void app_servos_on(void) { }
static void cmd_on(int force, int stay)
{
  hw_rails(1);
  for (uint32_t t = hw_ms(); !hw_rails_good() && hw_ms() - t < 500; ) hw_idle();
  if (!hw_rails_good()) { say("servo supplies did not come up (legs switch off, or input under 7.7 V): staying off\r\n"); hw_rails(0); return; }
  for (uint8_t i = 0; i < 4; i++) { hw_leg_power(i, 1); wait_ms(80); }
  wait_ms(300);                                             /* the servos take a moment to boot */
  int missing = 0;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++)
  {
    uint16_t model; present[i][j] = (uint8_t)(dxl_ping(sid(i, j), &model) == 0 || dxl_ping(sid(i, j), &model) == 0);
    if (!present[i][j]) { missing++; say("no answer from servo %d (leg %d %s)\r\n", sid(i, j), i + 1, j == 0 ? "hip" : j == 1 ? "knee" : "ankle"); }
  }
  if (missing && !force) { say("%d of 12 servos missing: legs stay limp. \"on force\" goes on with the ones that answered.\r\n", missing); return; }
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++)
  {
    int32_t p = 2048;
    if (present[i][j] && dxl_read(sid(i, j), A_POS, 4, &p)) { say("servo %d did not give its position: staying limp\r\n", sid(i, j)); return; }
    q[i][j] = present[i][j] ? to_deg(i, j, p) : ROBOT.stand[j];
  }
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) if (present[i][j])
  {
    dxl_write(sid(i, j), A_PROFVEL, 4, 0);
    dxl_write(sid(i, j), A_TORQUE, 1, 1);
  }
  send(); live = 1;
  if (ROBOT.claws) hw_tool_power(1);
  walk_reset(&wk);
  if (stay) { say("servos on, holding where they were\r\n"); return; }
  float t[4][3]; stand_pose(t); glide(t, 2500);
  say("servos on, moving to the stand over 2.5 s\r\n");
}

static void cmd_status(void)
{
  for (int i = 0; i < 4; i++)
  {
    say("leg %d: %d mA |", i + 1, hw_leg_ma((uint8_t)i));
    for (int j = 0; j < 3; j++)
    {
      int32_t p = 0, c = 0, v = 0, t = 0, e = 0; uint8_t id = sid(i, j);
      if (dxl_read(id, A_POS, 4, &p)) { say("  %d: no answer |", id); continue; }
      dxl_read(id, A_CURRENT, 2, &c); dxl_read(id, A_VOLT, 2, &v); dxl_read(id, A_TEMP, 1, &t); dxl_read(id, A_HWERR, 1, &e);
      say("  %d: %.1f deg (%ld) %d mA %ld.%ld V %ld C%s |", id, (double)to_deg(i, j, p), (long)p, (int16_t)c, (long)(v / 10), (long)(v % 10), (long)t, e ? " ERROR" : "");
    }
    say("\r\n");
  }
  say("commanded:"); for (int i = 0; i < 4; i++) say("  [%.1f %.1f %.1f]", (double)q[i][0], (double)q[i][1], (double)q[i][2]);
  say("\r\nheight %.0f mm, gait %s, %.1f cycles/s, step %.0f mm, feet out +%.0f mm, placing failures %lu\r\n", (double)wk.height, wk.g->name, (double)wk.rate, (double)wk.step, (double)wk.stance, (unsigned long)bad_ticks);
}

static void cmd_cal(char *a)
{
  int leg, j; float v;
  if (!strncmp(a, "show", 4) || !*a)
  {
    say("assembly pose (every servo at 2048): hip %.0f, thigh %.0f, ankle %.0f\r\n", (double)ROBOT.zero[0], (double)ROBOT.zero[1], (double)ROBOT.zero[2]);
    for (int i = 0; i < 4; i++) say("leg %d  sign %+d %+d %+d   trim %.1f %.1f %.1f\r\n", i + 1, cal.sign[i][0], cal.sign[i][1], cal.sign[i][2], (double)cal.trim[i][0], (double)cal.trim[i][1], (double)cal.trim[i][2]);
  }
  else if (sscanf(a, "sign %d %d %f", &leg, &j, &v) == 3 && leg >= 1 && leg <= 4 && j >= 1 && j <= 3) { cal.sign[leg - 1][j - 1] = v < 0 ? -1 : 1; say("ok (not saved yet)\r\n"); }
  else if (sscanf(a, "trim %d %d %f", &leg, &j, &v) == 3 && leg >= 1 && leg <= 4 && j >= 1 && j <= 3) { cal.trim[leg - 1][j - 1] = v; say("ok (not saved yet)\r\n"); }
  else if (sscanf(a, "here %d %d", &leg, &j) == 2 && leg >= 1 && leg <= 4 && j >= 1 && j <= 3)
  {                                                         /* the joint is being held at its assembly angle: take the servo's present position as that angle */
    int32_t p;
    if (dxl_read(sid(leg - 1, j - 1), A_POS, 4, &p)) { say("no answer from servo %d\r\n", sid(leg - 1, j - 1)); return; }
    cal.trim[leg - 1][j - 1] = -cal.sign[leg - 1][j - 1] * (float)(p - 2048) / CPD;
    say("servo %d is at %ld: trim %.1f deg (not saved yet)\r\n", sid(leg - 1, j - 1), (long)p, (double)cal.trim[leg - 1][j - 1]);
  }
  else if (!strncmp(a, "save", 4)) say(hw_store_write(&cal, sizeof cal) ? "saving failed\r\n" : "saved\r\n");
  else if (!strncmp(a, "reset", 5)) { cal_default(); say("back to the built-in values (not saved yet)\r\n"); }
  else say("cal show | cal sign <leg 1-4> <joint 1-3> <1 or -1> | cal trim <leg> <joint> <deg> | cal here <leg> <joint> | cal save | cal reset\r\n");
}

static void claw(int side, float pct)
{
  if (pct < 0) pct = 0; if (pct > 100) pct = 100;
  hw_tool_pwm((uint8_t)side, (uint16_t)(cal.claw_us[side][0] + (cal.claw_us[side][1] - cal.claw_us[side][0]) * pct / 100.f));
}

static void help(void)
{
  say("%s robot. Lines starting with ~ go to the board (~? lists them).\r\n"
      "  on            power the legs, find the servos, stand up slowly      on hold   the same, but stay in the present pose\r\n"
      "  off           legs limp                                             stand     back to the stand\r\n"
      "  walk <mm/s> [direction deg, 0 = ahead, 90 = left] [turn deg/s]      stop\r\n"
      "  gait crawl|amble|trot|pace    rate <cycles/s>    step <mm lift>    h <mm height>    out <mm extra foot spread>\r\n"
      "  j <leg> <hip> <thigh> <ankle>   one leg to these joint angles      f <leg> <x> <y> <z>   one foot to a point (body frame, mm)\r\n"
      "  q             where every servo is, its current, voltage, temperature\r\n"
      "  cal ...       servo directions and centre trims (cal alone for help)\r\n", ROBOT.name);
  if (ROBOT.claws) say("  claw l|r|b <0-100>   open (0) to closed (100)      clawcal l|r <us open> <us closed>\r\n");
}

static void run(char *s)
{
  float a = 0, b = 0, c = 0, d = 0; int n; char w[12] = "";
  while (*s == ' ') s++;
  if (!*s) return;
  if (!strcmp(s, "?") || !strcmp(s, "help")) help();
  else if (!strcmp(s, "on")) cmd_on(0, 0);
  else if (!strcmp(s, "on force")) cmd_on(1, 0);
  else if (!strcmp(s, "on hold")) cmd_on(1, 1);
  else if (!strcmp(s, "off")) { app_servos_off(); say("legs limp\r\n"); }
  else if (!strcmp(s, "q")) cmd_status();
  else if (!strncmp(s, "cal", 3) && (s[3] == ' ' || !s[3])) cmd_cal(s + 3 + (s[3] == ' '));
  else if (!strncmp(s, "gait ", 5))
  {
    for (n = 0; n < 4; n++) if (!strcmp(s + 5, GAITS[n].name)) { wk.g = &GAITS[n]; wk.rate = GAITS[n].rate; say("gait %s, %.1f cycles/s\r\n", wk.g->name, (double)wk.rate); return; }
    say("gaits: crawl amble trot pace\r\n");
  }
  else if (sscanf(s, "rate %f", &a) == 1 && a >= .2f && a <= 3.f) wk.rate = a;
  else if (sscanf(s, "step %f", &a) == 1 && a >= 2 && a <= 40) wk.step = a;
  else if (sscanf(s, "out %f", &a) == 1 && a >= -20 && a <= 40) { wk.stance = a; if (live && !walking) { float t[4][3]; stand_pose(t); glide(t, 800); } }
  else if (sscanf(s, "h %f", &a) == 1 && a >= 10 && a <= 90) { wk.height = a; if (live && !walking) { float t[4][3]; stand_pose(t); glide(t, 1000); } }
  else if (ROBOT.claws && sscanf(s, "clawcal %1s %f %f", w, &a, &b) == 3 && a >= 500 && a <= 2500 && b >= 500 && b <= 2500)
  { n = w[0] == 'r'; cal.claw_us[n][0] = (uint16_t)a; cal.claw_us[n][1] = (uint16_t)b; say("ok (cal save keeps it)\r\n"); }
  else if (ROBOT.claws && sscanf(s, "claw %1s %f", w, &a) == 2)
  {
    if (!live) { say("legs are off: \"on\" first (it also powers the claws)\r\n"); return; }
    if (w[0] != 'r') claw(0, a);
    if (w[0] != 'l') claw(1, a);
  }
  else if (!live) say("legs are off: \"on\" first (? for help)\r\n");
  else if (!strcmp(s, "stand")) { float t[4][3]; for (int k = 0; k < 3; k++) wk.want[k] = 0; stand_pose(t); glide(t, 1200); }
  else if (!strcmp(s, "stop")) { pending = 0; for (int k = 0; k < 3; k++) wk.want[k] = 0; }
  else if ((n = sscanf(s, "walk %f %f %f", &a, &b, &c)) >= 1)
  {
    if (fabsf(a) > 300 || fabsf(c) > 120) { say("speed up to 300 mm/s, turn up to 120 deg/s\r\n"); return; }
    if (n < 2) b = 0; if (n < 3) c = 0;
    float want[3] = { a * cosf(b * 0.0174533f), a * sinf(b * 0.0174533f), c }, peak, k = 1.f;
    if (walk_check(&wk, want, &peak) || peak > JOINT_DPS)
    {                                                       /* too fast for this gait: find the share of the asked speed that works */
      float lo = 0, hi = 1, t[3];
      for (int it = 0; it < 7; it++) { k = (lo + hi) / 2; for (int m = 0; m < 3; m++) t[m] = want[m] * k; if (walk_check(&wk, t, &peak) || peak > JOINT_DPS) hi = k; else lo = k; }
      if (lo <= 0) { say("the %s gait cannot move at %.1f cycles/s on this robot (joints would turn faster than %.0f deg/s): try a lower \"rate\" or another gait\r\n", wk.g->name, (double)wk.rate, (double)JOINT_DPS); return; }
      k = lo * .96f; for (int m = 0; m < 3; m++) want[m] *= k;
      say("slowed to %.0f %% of that (%.0f mm/s, %.0f deg/s): the %s gait cannot go faster at %.1f cycles/s\r\n", (double)(k * 100), (double)hypotf(want[0], want[1]), (double)want[2], wk.g->name, (double)wk.rate);
    }
    if (!walk_valid)
    {                                                       /* the gait starts with the feet on their resting places: go to the stand first if not there */
      float t[4][3], far = 0; stand_pose(t);
      for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) far = fmaxf(far, fabsf(t[i][j] - q[i][j]));
      if (far > 1.5f || gliding) { glide(t, 1000); pending = 1; memcpy(pend, want, sizeof pend); return; }
      walk_start();
    }
    walking = 1; memcpy(wk.want, want, sizeof want);
  }
  else if (sscanf(s, "j %d %f %f %f", &n, &a, &b, &c) == 4 && n >= 1 && n <= 4)
  {
    float t[4][3]; memcpy(t, q, sizeof t); t[n - 1][0] = a; t[n - 1][1] = b; t[n - 1][2] = c;
    if (!kin_ok(n - 1, t[n - 1])) say("outside this leg's limits: hip %.0f..%.0f, thigh %.0f..%.0f, ankle %.0f..%.0f\r\n", (double)ROBOT.lim[n-1][0][0], (double)ROBOT.lim[n-1][0][1], (double)ROBOT.lim[n-1][1][0], (double)ROBOT.lim[n-1][1][1], (double)ROBOT.lim[n-1][2][0], (double)ROBOT.lim[n-1][2][1]);
    else glide(t, 1000);
  }
  else if (sscanf(s, "f %d %f %f %f", &n, &a, &b, &d) == 4 && n >= 1 && n <= 4)
  {
    float t[4][3], p[3] = { a, b, d }; memcpy(t, q, sizeof t);
    if (kin_ik(n - 1, p, t[n - 1]) || !kin_ok(n - 1, t[n - 1])) say("that point is out of reach or outside the joint limits\r\n"); else glide(t, 1000);
  }
  else say("? for help\r\n");
}

void app_init(void)
{
  if (hw_store_read(&cal, sizeof cal) || cal.magic != CAL_MAGIC) cal_default();
  memset(&wk, 0, sizeof wk); walk_reset(&wk);
  for (int i = 0; i < 4; i++) memcpy(q[i], ROBOT.stand, sizeof q[i]);
}

void app_char(char ch)
{
  if (ch == '\r' || ch == '\n') { con_write("\r\n", 2); line[len] = 0; len = 0; run(line); }
  else if ((ch == '\b' || ch == 0x7F) && len) { len--; con_write("\b \b", 3); }
  else if (ch >= ' ' && ch < 0x7F && len < sizeof line - 1) { line[len++] = ch; con_write(&ch, 1); }
}

void app_poll(void)
{
  uint32_t now = hw_ms();
  if (!live || now - last_tick < TICK_MS) return;
  float dt = (now - last_tick) / 1000.f; if (dt > .1f) dt = .1f;
  last_tick = now;
  if (gliding)
  {
    float u = (float)(now - glide_t0) / (float)glide_ms; if (u >= 1.f) { u = 1.f; gliding = 0; }
    float e = u * u * (3.f - 2.f * u);
    for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) q[i][j] = from[i][j] + (to[i][j] - from[i][j]) * e;
    send();
    if (!gliding && pending) { pending = 0; walk_start(); memcpy(wk.want, pend, sizeof pend); }
  }
  else if (walking)
  {
    if (walk_step(&wk, dt, q)) bad_ticks++;
    send();
    if (!wk.moving && wk.want[0] == 0 && wk.want[1] == 0 && wk.want[2] == 0 && fabsf(wk.v[0]) < .5f && fabsf(wk.v[1]) < .5f && fabsf(wk.v[2]) < .5f) walking = 0;
  }
}

#ifdef SIM                                                   /* for sim/sim.c */
uint32_t sim_bad(void) { return bad_ticks; }
void sim_pose(float p[3]) { memcpy(p, wk.pose, sizeof wk.pose); }
void sim_want(float p[3]) { memcpy(p, pending ? pend : wk.want, sizeof wk.want); }
#endif
