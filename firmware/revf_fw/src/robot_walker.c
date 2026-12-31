/* Simple X330 walker (print set mech/print_sets/simple_x330): plain box, ROBOTIS frames, no claws.
 * Numbers from the CAD scripts (simple_x330.py, rig.py): hip axes at x +17.9 and -79.0 in the CAD's frame, so +-48.45 about the middle,
 * y +-50, 17.5 mm above the underside; knee axis 44.5 mm out at the same height; thigh 46; floor point 70 mm down the shin. */
#include "robot.h"
#ifdef WALKER_SHAFT_SCREWS_OUT                            /* the two shaft-end screws of every S101 left out: the hinge can swing further out */
#define HIP_MAX 106
#else
#define HIP_MAX 58
#endif
#define LIM { { -16, HIP_MAX }, { -88, 64 }, { -118, 148 } }   /* 2 degrees inside the collision-tested range */
const robot_t ROBOT = {
  .name = "walker", .hx = 48.45f, .hy = 50.0f, .hz = 17.5f, .xk = 44.5f, .kz = 0.0f, .fem = 46.0f,
  .foot = { { 70, 0, 0 }, { 70, 0, 0 }, { 70, 0, 0 }, { 70, 0, 0 } },
  .lim = { LIM, LIM, LIM, LIM },
  .stand = { 30.0f, 20.0f, 110.0f },                     /* shins plumb, underside 36.8 mm above the floor; hip 30 sits mid-range */
  .zero = { 45.0f, 0.0f, 0.0f },                         /* assembly pose: leg straight out on the diagonal, level */
  .sign = { { 1, 1, 1 }, { -1, -1, -1 }, { -1, -1, -1 }, { 1, 1, 1 } },
  .claws = 0,
};
