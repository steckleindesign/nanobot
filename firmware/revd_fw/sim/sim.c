/* Desktop simulator for the rev D walking code. Compiles ../src/app.c unchanged and runs commands
 * against simulated time, reporting for each command: the range every joint used against its limits,
 * how often a servo sat on a limit, whether any foot target was out of reach, and the smallest
 * balance margin (how far the body centre stayed inside the feet on the ground, assuming the centre
 * of mass is at the body centre).
 *   make -C sim && ./sim/sim "h51 38" "w7 2"         (argument = command[@milliseconds to run])   */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "board.h"
GPIO_TypeDef sim_gpiog; DWT_Type sim_dwt; CoreDebug_Type sim_cd; uint32_t SystemCoreClock = 16000000;
static uint32_t now_ms = 0; static int quiet = 0;
uint32_t HAL_GetTick(void) { return now_ms; }
void HAL_Delay(uint32_t ms) { now_ms += ms; }
void HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g) { (void)p; (void)g; }
static char out_buf[1 << 16]; static size_t out_len = 0;
void usb_write(const char *s, uint32_t n) { if (out_len + n < sizeof out_buf) { memcpy(out_buf + out_len, s, n); out_len += n; } }
void usb_poll(void) { now_ms += 1; }   /* waits in the walking code spin on this: let time pass */
static uint32_t pulse[16];
void board_servo_write(uint8_t n, uint32_t us) { if (n < 16) pulse[n] = us; }

#ifdef APP_MG90S
#include "../src/app_mg90s.c"
#else
#include "../src/app.c"
#endif

static float cross2(float ax, float ay, float bx, float by) { return ax * by - ay * bx; }
/* distance from the origin to the inside of the convex polygon of the grounded feet (negative = outside) */
static float margin(float px[], float py[], int n)
{
  if (n < 3) return -99.0f;
  /* order the points by angle around their centroid */
  float cx = 0, cy = 0; for (int i = 0; i < n; i++) { cx += px[i] / n; cy += py[i] / n; }
  int idx[4]; float ang[4];
  for (int i = 0; i < n; i++) { idx[i] = i; ang[i] = atan2f(py[i] - cy, px[i] - cx); }
  for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) if (ang[idx[j]] < ang[idx[i]]) { int t = idx[i]; idx[i] = idx[j]; idx[j] = t; }
  float m = 1e9f;
  for (int i = 0; i < n; i++)
  {
    int a = idx[i], b = idx[(i + 1) % n];
    float ex = px[b] - px[a], ey = py[b] - py[a], len = sqrtf(ex * ex + ey * ey);
    float d = cross2(ex, ey, -px[a], -py[a]) / len;      /* + = origin on the left = inside for CCW order */
    if (d < m) m = d;
  }
  return m;
}

int main(int argc, char **argv)
{
  app_init();
  app_servos_on();
  for (int a = 1; a < argc; a++)
  {
    char cmd[64]; long run_ms = -1;
    strncpy(cmd, argv[a], sizeof cmd - 1); cmd[sizeof cmd - 1] = 0;
    char *at = strchr(cmd, '@'); if (at) { *at = 0; run_ms = atol(at + 1); }
    out_len = 0;
    for (char *p = cmd; *p; p++) app_char(*p);
    app_char('\r');
    float jmin[LEG_COUNT][JOINT_COUNT], jmax[LEG_COUNT][JOINT_COUNT]; long at_lim[LEG_COUNT][JOINT_COUNT] = { 0 }, ticks = 0;
    for (int l = 0; l < LEG_COUNT; l++) for (int j = 0; j < JOINT_COUNT; j++) { jmin[l][j] = 1e9f; jmax[l][j] = -1e9f; }
    float min_margin = 1e9f, zmin_all = 1e9f, zmax_all = -1e9f; uint32_t t_end = now_ms + (run_ms >= 0 ? (uint32_t)run_ms : 600000u), t0 = now_ms;
    int idle = 0;
    while (now_ms < t_end)
    {
      now_ms += 1; app_poll(); ticks++;
      float fx[4], fy[4], fz[4], zlow = 1e9f;
      for (int l = 0; l < LEG_COUNT; l++)
      {
        vec3_t p = leg_foot_pos(l);
        float hip_x = (l == LEG_FL || l == LEG_FR) ? BODY_HALF_LEN_MM : -BODY_HALF_LEN_MM, side = (l == LEG_FL || l == LEG_BL) ? 1.0f : -1.0f;
        fx[l] = hip_x + p.y; fy[l] = side * (BODY_HALF_WID_MM + p.x); fz[l] = p.z; if (p.z < zlow) zlow = p.z;
        if (p.z < zmin_all) zmin_all = p.z;
        if (p.z > zmax_all) zmax_all = p.z;
        for (int j = 0; j < JOINT_COUNT; j++)
        {
          float d = joint_get_deg(l, j), lo, hi; joint_limits_deg(l, j, &lo, &hi);
          if (d < jmin[l][j]) jmin[l][j] = d;
          if (d > jmax[l][j]) jmax[l][j] = d;
          if (d <= lo + 0.05f || d >= hi - 0.05f) at_lim[l][j]++;
        }
      }
      float gx[4], gy[4]; int n = 0;
      for (int l = 0; l < LEG_COUNT; l++) if (fz[l] < zlow + 3.0f) { gx[n] = fx[l] - com_x_mm; gy[n] = fy[l] - com_y_mm; n++; }   /* margin is measured from the assumed centre of mass */
      float m = margin(gx, gy, n); if (m < min_margin) min_margin = m;
      if (run_ms < 0) { idle = (!move_active && !act_active && !demo_active) ? idle + 1 : 0; if (idle > 300) break; }
    }
    printf("== %s  (%.1f s simulated)\n", cmd, (now_ms - t0) / 1000.0);
    if (!quiet) { fwrite(out_buf, 1, out_len, stdout); if (out_len && out_buf[out_len - 1] != '\n') printf("\n"); }
    int bad = 0;
    for (int l = 0; l < LEG_COUNT; l++)
    {
      printf("   %s ", leg_name[l]);
      for (int j = 0; j < JOINT_COUNT; j++)
      {
        float lo, hi; joint_limits_deg(l, j, &lo, &hi);
        printf(" %s %4.0f..%-4.0f [%3.0f..%-3.0f]%s", joint_name[j], jmin[l][j], jmax[l][j], lo, hi, at_lim[l][j] ? "*" : " ");
        if (at_lim[l][j]) bad = 1;
      }
      printf("\n");
    }
    printf("   foot height range %.0f..%.0f mm below the hips; smallest balance margin %.1f mm%s%s\n", -zmax_all, -zmin_all, min_margin,
           min_margin < 5.0f ? "  <-- tips or nearly tips" : "", bad ? "   (* = a joint sat on its limit)" : "");
    if (strstr(out_buf, "REACH")) printf("   !! a foot target was out of reach\n");
  }
  return 0;
}
