/* Leg maths and the gait: the same for both rev F robots. Ported from the walking preview on the website (rev-f-walk.js),
 * which was checked against the CAD. Pure C, no hardware: also built into sim/sim. */
#include <math.h>
#include <stddef.h>
#include "robot.h"
#define D 0.017453292519943295f
static const float SX[4] = { 1, 1, -1, -1 }, SY[4] = { 1, -1, 1, -1 };
static float wrap(float a) { while (a > 180.f) a -= 360.f; while (a < -180.f) a += 360.f; return a; }

void kin_fk(int i, const float q[3], float p[3])
{
  const robot_t *r = &ROBOT; const float *P = r->foot[i];
  float yaw = (i == 0 ? q[0] : i == 1 ? -q[0] : i == 2 ? 180.f - q[0] : 180.f + q[0]) * D, t = q[1] * D, s = (q[1] - q[2]) * D;
  float rad = r->xk + r->fem * cosf(t) + P[0] * cosf(s) - P[2] * sinf(s);
  float z   = r->hz + r->kz + r->fem * sinf(t) + P[0] * sinf(s) + P[2] * cosf(s);
  p[0] = SX[i] * r->hx + rad * cosf(yaw) - P[1] * sinf(yaw);
  p[1] = SY[i] * r->hy + rad * sinf(yaw) + P[1] * cosf(yaw);
  p[2] = z;
}

int kin_ik(int i, const float p[3], float q[3])
{
  const robot_t *r = &ROBOT; const float *P = r->foot[i];
  float tx = p[0] - SX[i] * r->hx, ty = p[1] - SY[i] * r->hy, r2 = tx * tx + ty * ty - P[1] * P[1];
  if (r2 <= 1.f) return 1;
  float rad = sqrtf(r2), yaw = (atan2f(ty, tx) - atan2f(P[1], rad)) / D;
  float h = i == 0 ? yaw : i == 1 ? -yaw : i == 2 ? 180.f - yaw : yaw - 180.f;
  float X = rad - r->xk, Z = p[2] - r->hz - r->kz, a = r->fem, b = hypotf(P[0], P[2]), tip = atan2f(P[2], P[0]);
  float c = (X * X + Z * Z - a * a - b * b) / (2.f * a * b);
  if (c > 1.f || c < -1.f) return 1;
  float bend = -acosf(c), knee = atan2f(Z, X) - atan2f(b * sinf(bend), a + b * cosf(bend));
  q[0] = wrap(h); q[1] = knee / D; q[2] = (tip - bend) / D;
  return 0;
}

int kin_ok(int i, const float q[3])
{
  for (int j = 0; j < 3; j++) if (!(q[j] >= ROBOT.lim[i][j][0] && q[j] <= ROBOT.lim[i][j][1])) return 0;
  return 1;
}

/* phase offsets FL, FR, RL, RR; share of the cycle a foot is on the floor; how far the body leans away from a lifted foot (mm) */
const gait_t GAITS[4] = {
  { "crawl", { .25f, .75f, 0, .5f }, .85f, 22, .1f, .8f },
  { "amble", { .25f, .75f, 0, .5f }, .62f,  8, .1f, 1.2f },
  { "trot",  { 0, .5f, .5f, 0 },     .52f,  0, 0,   1.5f },
  { "pace",  { 0, .5f, 0, .5f },     .54f,  0, 0,   1.5f },
};

static void ride(const float p[3], const float v[3], float t, float o[3])       /* body pose after moving at speed v for t seconds */
{
  float x = p[0], y = p[1], a = p[2], h = t / 8.f;
  for (int k = 0; k < 8; k++) { float m = (a + v[2] * h / 2.f) * D; x += (v[0] * cosf(m) - v[1] * sinf(m)) * h; y += (v[0] * sinf(m) + v[1] * cosf(m)) * h; a += v[2] * h; }
  o[0] = x; o[1] = y; o[2] = a;
}
static void to_world(const float p[3], const float n[2], float o[2]) { float c = cosf(p[2] * D), s = sinf(p[2] * D); o[0] = p[0] + c * n[0] - s * n[1]; o[1] = p[1] + s * n[0] + c * n[1]; }
static void to_body(const float p[3], const float w[2], float o[2]) { float c = cosf(p[2] * D), s = sinf(p[2] * D), x = w[0] - p[0], y = w[1] - p[1]; o[0] = c * x + s * y; o[1] = -s * x + c * y; }
static float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }

void walk_home(const walk_t *w, int i, float xy[2])
{
  float p[3]; kin_fk(i, ROBOT.stand, p);
  float hx = SX[i] * ROBOT.hx, hy = SY[i] * ROBOT.hy, d = hypotf(p[0] - hx, p[1] - hy), k = (d + w->stance) / d;
  xy[0] = hx + (p[0] - hx) * k; xy[1] = hy + (p[1] - hy) * k;
}

void walk_reset(walk_t *w)
{
  float p[3]; kin_fk(0, ROBOT.stand, p);
  if (!w->g) w->g = &GAITS[2];
  if (w->height <= 0) w->height = -p[2];
  if (w->step <= 0) w->step = 14;
  if (w->rate <= 0) w->rate = w->g->rate;
  w->h = w->height; w->phase = 0; w->moving = 0;
  for (int k = 0; k < 3; k++) w->pose[k] = w->v[k] = w->want[k] = 0;
  w->lean[0] = w->lean[1] = 0; w->lean_share = 1;
  for (int i = 0; i < 4; i++) { walk_home(w, i, w->feet[i]); w->feet[i][2] = 0; w->air[i] = 0; for (int k = 0; k < 3; k++) w->from[i][k] = w->feet[i][k]; }
}

int walk_step(walk_t *w, float dt, float q[4][3])
{
  const gait_t *g = w->g; float T = 1.f / w->rate, blend = 1.f - expf(-dt / .25f);
  for (int k = 0; k < 3; k++) w->v[k] += (w->want[k] - w->v[k]) * blend;
  w->h += clampf(w->height - w->h, -25.f * dt, 25.f * dt);                    /* the body rises and sinks at 25 mm/s */
  int going = hypotf(w->v[0], w->v[1]) > 1.5f || fabsf(w->v[2]) > 1.5f || hypotf(w->want[0], w->want[1]) > .5f || fabsf(w->want[2]) > .5f;
  w->moving = (uint8_t)(going || w->air[0] || w->air[1] || w->air[2] || w->air[3]);
  { float np[3]; ride(w->pose, w->v, dt, np); for (int k = 0; k < 3; k++) w->pose[k] = np[k]; }
  if (w->moving) { w->phase += dt / T; w->phase -= floorf(w->phase); }
  for (int i = 0; i < 4; i++)
  {
    float u = w->phase + g->off[i]; u -= floorf(u);
    if (u >= g->duty && w->moving)
    {
      if (!w->air[i]) { w->air[i] = 1; for (int k = 0; k < 3; k++) w->from[i][k] = w->feet[i][k]; }
      float s = (u - g->duty) / (1.f - g->duty), ahead[3], n[2], to[2];
      ride(w->pose, w->v, (1.f - s) * (1.f - g->duty) * T + g->duty * T / 2.f, ahead);
      walk_home(w, i, n); to_world(ahead, n, to);
      float e = s - sinf(6.2831853f * s) / 6.2831853f;
      w->feet[i][0] = w->from[i][0] + (to[0] - w->from[i][0]) * e;
      w->feet[i][1] = w->from[i][1] + (to[1] - w->from[i][1]) * e;
      w->feet[i][2] = w->step * (1.f - cosf(6.2831853f * s)) / 2.f;
    }
    else if (w->air[i]) { w->air[i] = 0; w->feet[i][2] = 0; }
  }
  /* a slow walker shifts its weight away from the foot it is about to lift, and back once that foot is down */
  float aim[2] = { 0, 0 };
  if (g->lean > 0 && w->moving) for (int i = 0; i < 4; i++)
  {
    float u = w->phase + g->off[i]; u -= floorf(u);
    float lead = g->lead, wt = u >= g->duty ? 1.f : u > g->duty - lead ? (u - g->duty + lead) / lead : u < lead ? 1.f - u / lead : 0.f, n[2];
    walk_home(w, i, n); float d = hypotf(n[0], n[1]);
    aim[0] -= wt * g->lean * n[0] / d; aim[1] -= wt * g->lean * n[1] / d;
  }
  float soft = 1.f - expf(-dt / .10f);
  for (int k = 0; k < 2; k++) w->lean[k] += (aim[k] - w->lean[k]) * soft;
  /* place the feet; if the full lean cannot be reached, lean less (the share comes back slowly, so the body does not jerk) */
  int bad = 0; float full[2] = { w->lean[0], w->lean[1] }, t[4][3];
  w->lean_share = clampf(w->lean_share + dt, 0.f, 1.f);
  for (;;)
  {
    float ln[2] = { full[0] * w->lean_share, full[1] * w->lean_share }, o[2], b[3]; bad = 0;
    to_world(w->pose, ln, o); b[0] = o[0]; b[1] = o[1]; b[2] = w->pose[2];
    for (int i = 0; i < 4; i++)
    {
      float f[3]; to_body(b, w->feet[i], f); f[2] = w->feet[i][2] - w->h;
      if (kin_ik(i, f, t[i]) || !kin_ok(i, t[i])) bad |= 1 << i;
    }
    if (!bad || w->lean_share <= 0.f) break;
    w->lean_share = clampf(w->lean_share - .05f, 0.f, 1.f);
  }
  for (int i = 0; i < 4; i++) if (!(bad & (1 << i))) for (int j = 0; j < 3; j++) q[i][j] = t[i][j];
  return bad;
}

/* Can the robot hold this speed in the steady gait? Runs two cycles on a copy: 0 = every foot placed; *peak = fastest joint, deg/s. */
int walk_check(const walk_t *w0, const float want[3], float *peak)
{
  walk_t w = *w0; float q[4][3], p[4][3], dt = 1.f / 30.f; int bad = 0, n = (int)(2.f / (w.rate * dt)) + 1;
  float h = w.height; walk_reset(&w); w.height = w.h = h; *peak = 0;
  for (int k = 0; k < 3; k++) w.want[k] = w.v[k] = want[k];
  for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) q[i][j] = ROBOT.stand[j];
  for (int t = 0; t < n; t++)
  {
    for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) p[i][j] = q[i][j];
    if (walk_step(&w, dt, q)) bad++;
    if (t >= n / 2) for (int i = 0; i < 4; i++) for (int j = 0; j < 3; j++) { float sp = fabsf(q[i][j] - p[i][j]) / dt; if (sp > *peak) *peak = sp; }
  }
  return bad;
}
