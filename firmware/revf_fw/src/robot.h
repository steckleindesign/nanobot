/* Rev F firmware: what differs between the two robots, and the leg maths they share (kin.c). No hardware in here.
 *
 * Body frame: +x front, +y left, z = 0 at the underside of the body, origin in the middle between the four hips.
 * Legs: 0 front left, 1 front right, 2 rear left, 3 rear right (board plugs J11, J12, J13, J14).
 * Joints: 0 hip (0 = straight ahead for the front legs, straight back for the rear ones, + = outwards),
 *         1 thigh (0 = level, + = up), 2 ankle (the fold between thigh and shin: shin angle = thigh - ankle, -90 = plumb). Degrees. */
#ifndef ROBOT_H
#define ROBOT_H
#include <stdint.h>
typedef struct {
  const char *name;
  float hx, hy, hz;          /* hip axis: distance from the body's middle along x and y, origin height above the underside */
  float xk, kz;              /* knee axis seen from the hip origin: outwards, upwards */
  float fem;                 /* knee axis to ankle axis */
  float foot[4][3];          /* the point that stands on the floor, in each leg's shin frame (x along the shin, y sideways, z) */
  float lim[4][3][2];        /* joint limits */
  float stand[3];            /* standing pose: gives the resting foot places and the default height */
  float zero[3];             /* ASSEMBLY POSE: the joint angles at which every servo is at its centre (2048) */
  int8_t sign[4][3];         /* servo counts per degree: +1 or -1 (first guess; corrected with "cal sign" at bring-up) */
  uint8_t claws;             /* 1 = the front shins carry claws on the hobby-servo outputs 1 (left) and 2 (right) */
} robot_t;
extern const robot_t ROBOT;

void  kin_fk(int leg, const float q[3], float p[3]);          /* joint angles -> floor point in the body frame */
int   kin_ik(int leg, const float p[3], float q[3]);          /* floor point -> joint angles; 0 = found */
int   kin_ok(int leg, const float q[3]);                      /* inside the joint limits */

/* steady walking: where the feet go */
typedef struct { const char *name; float off[4], duty, lean, lead, rate; } gait_t;
extern const gait_t GAITS[4];
typedef struct {
  const gait_t *g;
  float want[3], v[3];            /* asked and present speed: forward mm/s, to the left mm/s, turning deg/s */
  float pose[3];                  /* where the body is on the floor: x, y, heading (deg) */
  float h, height, step, rate, stance;   /* present and wanted height (mm), step lift (mm), cycles per second, extra foot spread (mm) */
  float phase, feet[4][3], from[4][3], lean[2], lean_share;
  uint8_t air[4], moving;
} walk_t;
void  walk_reset(walk_t *w);
/* advance by dt seconds and give the joint angles; returns a bit per leg whose foot could not be placed (its q is left alone) */
int   walk_step(walk_t *w, float dt, float q[4][3]);
int   walk_check(const walk_t *w, const float want[3], float *peak);
void  walk_home(const walk_t *w, int leg, float xy[2]);
#endif
