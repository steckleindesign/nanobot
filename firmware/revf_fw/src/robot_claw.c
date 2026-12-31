/* Rev F claw robot (print set mech/print_sets/hybrid_xl330): drawer body, tray, claws on the front shins.
 * Numbers from the CAD scripts (sreach.py, stack.py): hips at +-79, +-63.8, origin 12 mm above the underside;
 * knee axis 7.5 out and 41.2 up from there; thigh 46; floor point 70 mm down the shin. */
#include "robot.h"
#define LIM { { -53, 91 }, { -40, 116 }, { -100, 84 } }   /* the range the cables and parts were collision-tested over (a box: the real limit is a 3-D table, not in here yet) */
const robot_t ROBOT = {
  .name = "claw", .hx = 79.0f, .hy = 63.8f, .hz = 12.0f, .xk = 7.5f, .kz = 41.2f, .fem = 46.0f,
  .foot = { { 70, 0, 0 }, { 70, 0, 0 }, { 70, 0, 0 }, { 70, 0, 0 } },
  .lim = { LIM, LIM, LIM, LIM },
  .stand = { 45.0f, -32.3f, 57.7f },                     /* shins plumb, underside 41.4 mm above the floor */
  .zero = { 45.0f, 0.0f, 0.0f },                         /* assembly pose: leg straight out on the diagonal, level */
  .sign = { { 1, 1, 1 }, { -1, -1, -1 }, { -1, -1, -1 }, { 1, 1, 1 } },
  .claws = 1,
};
