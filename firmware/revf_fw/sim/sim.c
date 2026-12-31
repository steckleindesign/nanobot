/* Desk test of the rev F walking code: no hardware. Builds src/app.c, src/kin.c, src/dxlproto.c and one robot file against a
 * fake board with twelve pretend servos, then checks the maths against numbers taken from the CAD and runs the console commands.
 *   make -C sim        builds and runs both robots' tests
 *   ./sim_walker -i    type console commands by hand (time runs at 1 ms per poll) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../inc/hw.h"
#include "../src/robot.h"
#include "../src/dxlproto.h"
void app_init(void); void app_char(char c); void app_poll(void); uint8_t app_servos_live(void);

static uint32_t now_ms; static int quiet, fails;
static int32_t pos[50], goal_n; static uint8_t torque[50], rails, legp[4], gone[50];
static float maxspeed, qmin[4][3], qmax[4][3]; static int32_t lastpos[50]; static uint32_t lastt[50];
uint32_t hw_ms(void) { return now_ms; }
void con_write(const char *s, uint32_t n) { if (!quiet) fwrite(s, 1, n, stdout); }
void hw_idle(void) { now_ms++; }
void hw_rails(uint8_t on) { rails = on; }
uint8_t hw_rails_good(void) { return rails; }
void hw_leg_power(uint8_t leg, uint8_t on) { legp[leg] = on; }
uint8_t hw_leg_fault(void) { return 0; }
int hw_leg_ma(uint8_t leg) { return legp[leg] ? 150 : 0; }
void hw_tool_power(uint8_t on) { (void)on; }
void hw_tool_pwm(uint8_t ch, uint16_t us) { if (!quiet && us) printf("[claw output %d: %u us]\n", ch + 1, us); }
int hw_tool_ma(uint8_t ch) { (void)ch; return 0; }
static int there(uint8_t id) { int leg = id / 10 - 1, j = id % 10; return id < 50 && leg >= 0 && leg < 4 && j >= 1 && j <= 3 && rails && legp[leg] && !gone[id]; }
int dxl_ping(uint8_t id, uint16_t *model) { if (!there(id)) return 1; *model = 1200; return 0; }
int dxl_read(uint8_t id, uint16_t addr, uint8_t len, int32_t *val)
{
  (void)len; if (!there(id)) return 1;
  *val = addr == 132 ? pos[id] : addr == 144 ? 51 : addr == 146 ? 31 : addr == 126 ? 40 : 0; return 0;
}
int dxl_write(uint8_t id, uint16_t addr, uint8_t len, int32_t val) { (void)len; if (!there(id)) return 1; if (addr == 64) torque[id] = (uint8_t)val; return 0; }
void dxl_goal(const uint8_t *id, const int32_t *p, uint8_t n)
{
  goal_n++;
  for (int k = 0; k < n; k++) if (there(id[k]) && torque[id[k]])
  {
    if (lastt[id[k]] && now_ms > lastt[id[k]]) { float sp = fabsf((float)(p[k] - lastpos[id[k]])) * 360.f / 4096.f * 1000.f / (float)(now_ms - lastt[id[k]]); if (sp > maxspeed) maxspeed = sp; }
    lastpos[id[k]] = p[k]; lastt[id[k]] = now_ms; pos[id[k]] = p[k];
    float deg = (float)(p[k] - 2048) * 360.f / 4096.f; int leg = id[k] / 10 - 1, j = id[k] % 10 - 1;
    if (deg < qmin[leg][j]) qmin[leg][j] = deg; if (deg > qmax[leg][j]) qmax[leg][j] = deg;
  }
}
static uint8_t store[256]; static int stored;
int hw_store_read(void *b, uint32_t n) { if (!stored) return 1; memcpy(b, store, n); return 0; }
int hw_store_write(const void *b, uint32_t n) { memcpy(store, b, n); stored = 1; return 0; }

static void type(const char *s) { if (!quiet) printf("> %s", s); for (; *s; s++) app_char(*s); app_char('\r'); }
static void run_ms(uint32_t ms) { for (uint32_t t = now_ms + ms; now_ms < t; now_ms++) app_poll(); }
static void check(int ok, const char *what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }

typedef struct { int leg; float q[3], p[3]; } ref_t;
static const ref_t REF[] = {
#ifdef WALKER
  {0,{30,20,110},{124.423f,93.863f,-36.767f}}, {0,{45,20,110},{110.482f,112.032f,-36.767f}}, {0,{0,-30,40},{156.729f,50.000f,-71.278f}}, {0,{100,60,140},{34.618f,128.445f,-11.599f}},
  {1,{30,20,110},{124.423f,-93.863f,-36.767f}}, {1,{100,60,140},{34.618f,-128.445f,-11.599f}}, {2,{30,20,110},{-124.423f,93.863f,-36.767f}}, {2,{0,-30,40},{-156.729f,50.000f,-71.278f}},
  {3,{45,20,110},{-110.482f,-112.032f,-36.767f}}, {3,{100,60,140},{-34.618f,-128.445f,-11.599f}},
#else
  {0,{45,-32.3f,57.7f},{111.797f,96.597f,-41.380f}}, {0,{0,10,30},{197.580f,63.800f,37.246f}}, {0,{80,100,-60},{67.493f,-1.460f,122.443f}}, {0,{-40,-20,80},{108.547f,39.007f,-31.469f}},
  {1,{45,-32.3f,57.7f},{111.797f,-96.597f,-41.380f}}, {1,{80,100,-60},{67.493f,1.460f,122.443f}}, {2,{45,-32.3f,57.7f},{-111.797f,96.597f,-41.380f}}, {2,{-40,-20,80},{-108.547f,39.007f,-31.469f}},
  {3,{0,10,30},{-197.580f,-63.800f,37.246f}}, {3,{80,100,-60},{-67.493f,1.460f,122.443f}},
#endif
};

static void walk_test(const char *gait, const char *cmd, uint32_t ms)
{
  char b[40]; quiet = 1; maxspeed = 0;
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) { qmin[i][j] = 1e9f; qmax[i][j] = -1e9f; }
  memset(lastt, 0, sizeof lastt);
  type("stand"); run_ms(1500);
  snprintf(b, sizeof b, "gait %s", gait); type(b); type(cmd); extern void sim_want(float p[3]); float v[3]; sim_want(v); run_ms(ms); type("stop"); run_ms(2500);
  quiet = 0;
  /* the status line carries the failure count; ask the app through its own console */
  extern uint32_t sim_bad(void); extern void sim_pose(float p[3]);
  float p[3]; sim_pose(p);
  float T = ms / 1000.f, tol = 12.f + 0.12f * hypotf(v[0], v[1]) * T, turn = v[2] * T, c = cosf(turn * .0174533f / 2), s_ = sinf(turn * .0174533f / 2);
  float ex = (v[0] * c - v[1] * s_) * T, ey = (v[0] * s_ + v[1] * c) * T;      /* where that speed should have taken it (exact for straight lines and for turning on the spot) */
  char what[260]; snprintf(what, sizeof what, "%s, \"%s\" for %.0f s at the granted %.0f mm/s, %.0f deg/s: ended at x %.0f y %.0f mm, heading %.0f deg (expected %.0f, %.0f, %.0f); fastest joint %.0f deg/s; feet not placed on %lu ticks",
                           gait, cmd, (double)T, (double)hypotf(v[0], v[1]), (double)v[2], (double)p[0], (double)p[1], (double)p[2], (double)ex, (double)ey, (double)turn, (double)maxspeed, (unsigned long)sim_bad());
  check(sim_bad() == 0 && maxspeed < 480.f && fabsf(p[0] - ex) < tol && fabsf(p[1] - ey) < tol && fabsf(p[2] - turn) < 8.f, what);
}

int main(int argc, char **argv)
{
  for (int i = 0; i < 50; i++) pos[i] = 2048;
  app_init();
  if (argc > 1 && !strcmp(argv[1], "-i"))
  {
    char l[100]; printf("%s robot on the desk. Type commands; an empty line runs 1 s of time; ctrl-D ends.\n", ROBOT.name);
    while (fgets(l, sizeof l, stdin)) { l[strcspn(l, "\n")] = 0; if (*l) type(l); else run_ms(1000); run_ms(50); }
    return 0;
  }
  printf("---- %s robot ----\n", ROBOT.name);
  { uint8_t pk[16], par[1]; uint32_t n = dxl_build(pk, 1, DXL_PING, par, 0);
    check(n == 10 && pk[8] == 0x19 && pk[9] == 0x4E, "ping packet for ID 1 ends in 19 4E, as in the ROBOTIS manual");
    static const uint8_t st[] = { 0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x07, 0x00, 0x55, 0x00, 0x06, 0x04, 0x26, 0x65, 0x5D }; uint8_t o[4], e;
    check(dxl_parse(st, sizeof st, 1, o, 4, &e) == 3 && o[0] == 6 && o[1] == 4 && o[2] == 0x26, "the manual's ping reply (model 1030, firmware 38) is read correctly"); }
  { float worst = 0; for (unsigned k = 0; k < sizeof REF / sizeof *REF; k++) { float p[3]; kin_fk(REF[k].leg, REF[k].q, p); for (int a = 0; a < 3; a++) worst = fmaxf(worst, fabsf(p[a] - REF[k].p[a])); }
    char w[100]; snprintf(w, sizeof w, "foot positions match the CAD at %u poses (worst difference %.3f mm)", (unsigned)(sizeof REF / sizeof *REF), (double)worst); check(worst < 0.02f, w); }
  { float worst = 0; int n = 0, miss = 0;
    for (int leg = 0; leg < 4; leg++) for (float h = ROBOT.lim[leg][0][0]; h <= ROBOT.lim[leg][0][1]; h += 9) for (float t = ROBOT.lim[leg][1][0]; t <= ROBOT.lim[leg][1][1]; t += 9) for (float a = 5; a <= ROBOT.lim[leg][2][1] && a < 175; a += 9)
    { float q0[3] = { h, t, a }, p[3], q1[3]; if (ROBOT.xk + ROBOT.fem * cosf(t * .0174533f) + 70.f * cosf((t - a) * .0174533f) < 5.f) continue;   /* foot behind the hip axis: two answers */
      kin_fk(leg, q0, p); if (kin_ik(leg, p, q1)) { miss++; continue; } n++; for (int j = 0; j < 3; j++) worst = fmaxf(worst, fabsf(q1[j] - q0[j])); }
    char w[120]; snprintf(w, sizeof w, "angles -> foot -> angles gives the same angles at %d poses (worst %.3f deg, %d not solved)", n, (double)worst, miss); check(worst < 0.05f && miss == 0, w); }
  quiet = 1; type("on"); quiet = 0;
  check(app_servos_live(), "\"on\" finds twelve servos and switches them on");
  run_ms(3000);
  { float worst = 0; for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) { float sgn = (i == 0 || i == 3) ? 1.f : -1.f; float deg = ROBOT.zero[j] + sgn * (float)(pos[(i + 1) * 10 + j + 1] - 2048) * 360.f / 4096.f; worst = fmaxf(worst, fabsf(deg - ROBOT.stand[j])); }
    char w[100]; snprintf(w, sizeof w, "after \"on\" every joint is at the standing pose (worst %.2f deg)", (double)worst); check(worst < 0.1f, w); }
  walk_test("trot", "walk 60", 6000);
  walk_test("crawl", "walk 25", 8000);
  walk_test("trot", "walk 40 90", 5000);
  walk_test("trot", "walk 0 0 30", 6000);
  walk_test("amble", "walk -40", 5000);
  walk_test("pace", "walk 40", 5000);
  quiet = 1; gone[23] = 1; type("off"); type("on"); quiet = 0;
  check(!app_servos_live(), "with servo 23 unplugged, \"on\" leaves the legs limp");
  gone[23] = 0;
  printf(fails ? "%d CHECKS FAILED\n" : "all checks passed\n", fails);
  return fails != 0;
}
