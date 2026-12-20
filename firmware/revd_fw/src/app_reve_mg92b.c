/* REV E BOARD WITH MG92B SERVOS (Paul's second rev E robot, 2026-12-19, with the cover; no Pi). make ROBOT=reve_mg92b.
 * Generated 2026-12-19 from app_reve_seek.c (the newest walking code) with the robot numbers of app.c (the MG92B robot):
 * femur 40, joint ranges, servo centres 1500 and directions, h35 55 e40 r40 u40 v300 Y100. Body stays 92 x 52 (rev E hip holes).
 * NONE of these numbers has been checked on this robot. The comment below is the MG90S rev E robot's.
 * REV E ROBOT (MG90S servos, JLCPCB nylon hip brackets and 35 mm knee links, sensor deck). make ROBOT=reve_seek.
 * Made 2026-12-17 from src/app.c (the MG92B robot's walking code, which has the commands the camera search on
 * the Pi needs: T steer, B press, G) by changing ONLY the robot-specific numbers: servo centres and directions,
 * joint ranges, leg and body sizes, and the walk defaults Paul tuned on this robot. src/app_reve.c is the same
 * robot on the older MG90S walking code (no T, no B), kept because that is the walk he tuned and filmed. */
/* nanobot rev D walking code: kinematics, gaits, moves and the command line.
 * Ported 2026-11-29 from the Nucleo firmware (nbfirmware/Core/Src/main.c) by port_app.py.
 * Board specifics live in main.c / usb.c; this file reaches the hardware only through
 * board_servo_write(), usb_write(), usb_poll() and the IMU pins PG7/PG8 (Qwiic J7). */
/* Includes ------------------------------------------------------------------*/
#include "board.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint8_t     out;    /* board output number, 0 = header 1 */
  const char *name;   /* header on the board */
  const char *pin;    /* timer channel / MCU pin */
} servo_t;

/* Per-servo calibration: the pulse at joint angle 0 and which way the pulse
 * runs. The swing either side of 0 is a property of the joint TYPE, not of the
 * servo, and lives in the *_SWING_*_DEG defines next to the table. Positive
 * joint directions:
 *
 *   hip     + forward (toward the robot's nose)      - back
 *   knee    + bent (crouching)                       - down (standing)
 *   foot    + pointed out                            - bent inwards
 */
typedef struct
{
  uint16_t neutral;   /* pulse at joint angle 0, us                       */
  int8_t   dir;       /* +1: a larger pulse moves the joint positive, -1: smaller */
} servo_cal_t;

typedef enum { LEG_FL = 0, LEG_FR, LEG_BL, LEG_BR, LEG_COUNT } leg_t;

/* A point in a leg's own frame, in mm. Origin: hip (coxa) axis at hip height.
 *   x  outward from the body side (along the coxa when the hip is at 0)
 *   y  forward (toward the robot's front)
 *   z  up (feet on the ground are at negative z)
 * The frame is identical for all four legs, so one set of numbers describes a
 * symmetric stance. */
typedef struct { float x, y, z; } vec3_t;

/* One keyframe of an action: where all four feet should be (leg frames) and how
 * long to take getting there from the previous keyframe. */
typedef struct
{
  vec3_t   feet[LEG_COUNT];
  uint16_t ms;
  uint8_t  ease;      /* 1 = smoothstep in/out (gentle start and stop), 0 = linear */
} keyframe_t;

/* Body pose relative to its nominal standing position: translation in mm and
 * rotation in degrees. Body frame: x forward, y left, z up, origin at centre. */
typedef struct
{
  float dx, dy, dz;          /* surge (fwd), sway (left), heave (up) */
  float roll, pitch, yaw;    /* about x, y, z */
} body_pose_t;
typedef enum { JOINT_HIP = 0, JOINT_KNEE, JOINT_FOOT, JOINT_COUNT } joint_t;

/* A body pose: joint angles in degrees, [leg][joint]. 0 = calibrated neutral.
 * hip:  + forward / - back     knee: + bent / - down     foot: + out / - in */
typedef struct
{
  const char *name;
  float       deg[LEG_COUNT][JOINT_COUNT];   /* {hip, knee, foot} per leg */
} pose_t;

/*
 *  PWM pins
 *  A0
 *  A1
 *  A2
 *  A3
 *  A6
 *  D10
 *  D9
 *  D6
 *  D3
 *  D2
 *  D0
 *  D1
 */

/* Servo swings
 *  S0: 2100, 1750, 1050
 *  S1: 1550, 1420, 1100
 *  S2: 1750, 1250, 1000
 *  S3: 1000, 1300, 2100
 *  S4: 1150, 1500, 1900
 *  S5: 1100, 1500, 1600
 *  S6: 1150, 1600, 2000
 *  S7: 1800, 1450, 1300
 *  S8:  900, 1180, 1900
 *  S9: 1900, 1660,  900
 *  S10:1400, 1550, 1800
 *  S11:1750, 1400, 1050
 */

/*
 *  Hip/Knee/Foot swings/direction (back, neutral, front)
 *  Hip:
 *  	Front Left:  1400, 1550, 1800   s10
 *  	Front Right: 1550, 1420, 1100   s1
 *  	Back  Left:  1100, 1500, 1600   s5
 *  	Back  Right: 1800, 1450, 1300   s7
 *  Knee:
 *  	Front Left:  1750, 1250, 1000   s2
 *  	Front Right: 1150, 1500, 1900   s4
 *  	Back  Left:  1150, 1600, 2000   s6
 *  	Back  Right: 1750, 1400, 1050   s11
 *  Foot:
 *  	Front Left:   900, 1180, 1900  s8
 *  	Front Right: 1900, 1660,  900  s9
 *  	Back  Left:  2100, 1750, 1050  s0
 *  	Back  Right: 1000, 1300, 2100  s3
 */


/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SERVO_COUNT       12
#define SERVO_MIN_US      500     /* hard limits: never drive past these */
#define SERVO_MAX_US      2500
#define SERVO_CENTER_US   1500
#define SERVO_STEP_SMALL  10
#define SERVO_STEP_LARGE  50
#define CMD_MAX_LEN       31

/* MG90-class servos move roughly 10 us per degree. Only used to turn joint
 * angles into pulses; the calibrated swing ends still bound every move. */
#define SERVO_US_PER_DEG  10.0f
#define MOVE_TICK_MS      20       /* one servo frame */
#define MOVE_DEFAULT_MS   1000     /* default duration of a pose change */

/* ---- Leg geometry for inverse kinematics (mm) --------------------------------
 * Insect-style leg: hip (coxa) rotates about a vertical axis, knee (femur) and
 * foot (tibia) are pitch joints. Lengths from the "Compact 3D leg" design;
 * measure the built leg axis-to-axis and correct these if they differ. */
#define COXA_LEN_MM        20.0f   /* hip axis  -> knee axis, horizontal */
#define FEMUR_LEN_MM       40.0f   /* knee axis -> foot axis             */
#define TIBIA_LEN_MM       40.0f   /* foot axis -> foot tip              */

/* Kinematic angle of each joint when its servo sits at the calibrated neutral.
 * These tie the servo "0 deg" to real geometry. Check them against the robot:
 *   HIP_NEUTRAL_DEG   hip yaw at neutral. 0 = leg points straight out sideways.
 *   KNEE_NEUTRAL_DEG  femur elevation above horizontal at neutral (+ = up).
 *   FOOT_NEUTRAL_DEG  tibia angle relative to the femur at neutral:
 *                     0 = in line with the femur, -90 = perpendicular, hanging down. */
#define HIP_NEUTRAL_DEG     0.0f
#define KNEE_NEUTRAL_DEG    0.0f
#define FOOT_NEUTRAL_DEG  -90.0f

/* Default stance used by h<mm>, the body actions and the gait: how far out
 * each foot sits from its hip. The fore/aft offset is per leg (stance_fwd[]):
 * at boot it is set so each hip sits in the CENTRE of its calibrated swing
 * (front feet a little ahead of their hips, back feet behind: a mild X stance),
 * which is what leaves the most room to step. e<mm> overrides it. */
#define STANCE_OUT_MM      55.0f   /* default; h <height> <out> changes it. Paul 2026-12-11: h45 55 with e40 balances with the power bank on board (was 75 with h30, set 2026-12-01 without the bank) */

#define DEG2RAD           (3.14159265f / 180.0f)
#define RAD2DEG           (180.0f / 3.14159265f)

/* ---- Body geometry (mm): hip axis positions relative to the body centre -----
 * The hip screws (one per hip, on the hip axis) form a rectangle on the body
 * PCB: 100 mm front to back, 45 mm side to side (hip PCB, 2026-11-18).
 * The actions that rotate the body (twist, roll, pitch) and the turning part
 * of the drive gait depend on these; height, sway, surge and straight walking
 * do not. */
#define BODY_HALF_LEN_MM   46.0f   /* rev E hip holes are 92 mm apart front to back */
#define BODY_HALF_WID_MM   26.0f   /* rev E hip holes are 52 mm apart side to side */

/* ---- Action defaults --------------------------------------------------------- */
#define ACT_MAX_KF         16
#define ACT_HEIGHT_MM      35.0f   /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 45. default body height for the walk and body actions; h<mm> changes it. 45 with the power bank on board (Paul 2026-12-11; was 30 = crouched, 2026-12-01); the neutral pose is 40 */
#define ACT_PERIOD_MS      2000    /* one oscillation cycle */
#define BOB_AMP_MM         12.0f
#define SWAY_AMP_MM        15.0f
#define SURGE_AMP_MM       15.0f
#define TWIST_AMP_DEG      15.0f
#define ROLL_AMP_DEG       10.0f
#define PITCH_AMP_DEG      10.0f
#define CIRCLE_RAD_MM      12.0f
#define GAIT_STEP_MM       40.0f   /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 60. default foot swing distance per step; r<mm> changes it */
#define GAIT_LIFT_MM       40.0f   /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 30. default foot clearance during swing; u<mm> changes it */
#define GAIT_PHASE_MS      300     /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 600. time for one leg's step (one of four phases) */
/* Standing body lean (mm): all four feet sit this far behind their nominal
 * stance, so the body and its mass sit this far AHEAD of the feet. The creep
 * lifts one leg at a time and the robot tipped back whenever a back leg lifted
 * (the mass fell behind the line from the other back foot to the diagonal
 * front foot); carrying the body forward keeps it inside the support triangle.
 * b<mm> changes it at runtime. */
#define BODY_LEAN_MM        0.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
/* Index -> timer channel -> pin. Order matches the servo numbering used in the
 * UART interface (s0..s11). */
static const servo_t servos[SERVO_COUNT] = {
  {  0, "header 1",  "TIM3_CH1 PE2"  },   /* 0  */
  {  1, "header 2",  "TIM3_CH2 PE3"  },   /* 1  */
  {  2, "header 3",  "TIM3_CH3 PE4"  },   /* 2  */
  {  3, "header 4",  "TIM8_CH1 PC6"  },   /* 3  */
  {  4, "header 5",  "TIM8_CH2 PC7"  },   /* 4  */
  {  5, "header 6",  "TIM8_CH3 PC8"  },   /* 5  */
  {  6, "header 7",  "TIM1_CH1 PC0"  },   /* 6  */
  {  7, "header 8",  "TIM1_CH2 PC1"  },   /* 7  */
  {  8, "header 9",  "TIM1_CH3 PC2"  },   /* 8  */
  {  9, "header 10", "TIM4_CH1 PD12" },   /* 9  */
  { 10, "header 11", "TIM4_CH2 PD13" },   /* 10 */
  { 11, "header 12", "TIM4_CH3 PD14" },   /* 11 */
};

/* Joint swing from angle 0, in degrees, per joint type (SERVO_US_PER_DEG us
 * each). The hips are mirrored front/back: every hip swings HIP_SWING_END_DEG
 * toward its own end of the body (front hips forward, back hips back) and only
 * HIP_SWING_MID_DEG toward the body's middle, where the leg meets the body. */
#define HIP_SWING_END_DEG    90.0f   /* measured by Paul 2026-11-30: 900 us, leg straight along the body (was 40) */
#define HIP_SWING_MID_DEG    40.0f   /* measured by Paul 2026-11-30: legs collide at about 400 us */
#define KNEE_SWING_DOWN_DEG  40.0f   /* knee negative: leg straightens, standing tall */
#define KNEE_SWING_BENT_DEG  55.0f   /* knee positive: femur up (crouch). 40 until 2026-11-30; raised so a foot can lift 16-18 mm at the low sprawl stance. To be confirmed by hand on the robot (Jk45, Jk50, Jk55). */
#define FOOT_SWING_IN_DEG    40.0f   /* foot negative: tucked under */
#define FOOT_SWING_OUT_DEG   90.0f   /* Paul 2026-12-01: "full 90 deg" (was a guess of 60) */   /* foot positive: pointed out */

/* Pulse at joint angle 0 and pulse direction, per servo. Rev D build 2026-11-29: MG92B servos,
 * horns fitted at 1500 us. Leg-to-corner assignment assumes the robot's front is the board edge
 * between headers 4-6 and 10-12. Directions checked on the robot with Paul: hips as carried over
 * from the old robot (2026-11-29); feet all reversed from the old robot (2026-11-29); knees all
 * reversed from the old robot (2026-11-30: in a pose commanded as "knees down 20" the femurs sloped
 * UP away from the body). Knees flipped BACK on 2026-12-01: Paul reports all four reversed again on
 * the robot as it now stands (it holds the neutral pose now, so the legs were evidently refitted). The
 * knee directions therefore match the original robot's again. Check: x1 ("stand") must RAISE the body (confirmed by Paul 2026-12-01).
 * Feet flipped BACK the same day too: h40 72 moved the feet inward. So every direction now matches
 * the original robot. Check: h40 72 must flare the lower legs OUTWARD. */
static const servo_cal_t servo_cal[SERVO_COUNT] = {
  { 1500, +1 },   /* S0  header 1   BL hip   */
  { 1500, +1 },   /* S1  header 2   BL knee  */
  { 1500, -1 },   /* S2  header 3   BL foot  */
  { 1500, +1 },   /* S3  header 4   FL hip   */
  { 1500, -1 },   /* S4  header 5   FL knee  */
  { 1500, +1 },   /* S5  header 6   FL foot  */
  { 1500, -1 },   /* S6  header 7   BR hip   */
  { 1500, -1 },   /* S7  header 8   BR knee  */
  { 1500, +1 },   /* S8  header 9   BR foot  */
  { 1500, -1 },   /* S9  header 10  FR hip   */
  { 1500, +1 },   /* S10 header 11  FR knee  */
  { 1500, -1 },   /* S11 header 12  FR foot  */
};

/* Which servo drives which joint: [leg][joint] -> servo index. */
static const uint8_t joint_servo[LEG_COUNT][JOINT_COUNT] = {
  /*        hip  knee  foot */
  /* FL */ {  3,   4,    5 },
  /* FR */ {  9,  10,   11 },
  /* BL */ {  0,   1,    2 },
  /* BR */ {  6,   7,    8 },
};

static const char *const leg_name[LEG_COUNT]     = { "FL", "FR", "BL", "BR" };
static const char *const joint_name[JOINT_COUNT] = { "hip", "knee", "foot" };
static const char        joint_key[JOINT_COUNT]  = { 'h', 'k', 'f' };

/* Named poses. Degrees from neutral, per leg { hip, knee, foot }:
 *   hip   + forward   - back
 *   knee  + bent      - down (standing)
 *   foot  + out       - in
 * Magnitudes are STARTING GUESSES to tune on the hardware. Values beyond a
 * joint's calibrated swing are clamped to the swing end, so +-90 means "as far
 * as it goes that way". Legs are ordered FL, FR, BL, BR. */
static const pose_t poses[] = {
  /* everything at calibrated neutral */
  { "neutral", { {   0,   0,   0 }, {   0,   0,   0 }, {   0,   0,   0 }, {   0,   0,   0 } } },
  /* knees down, feet flat: tall standing */
  { "stand",   { {   0, -40,   0 }, {   0, -40,   0 }, {   0, -40,   0 }, {   0, -40,   0 } } },
  /* knees bent, feet tucked in: low crouch */
  { "crouch",  { {   0,  40, -40 }, {   0,  40, -40 }, {   0,  40, -40 }, {   0,  40, -40 } } },
  /* front hips forward, back hips back, legs otherwise neutral */
  { "spread",  { {  30,   0,   0 }, {  30,   0,   0 }, { -30,   0,   0 }, { -30,   0,   0 } } },
  /* knees fully bent, feet fully in: legs folded, body on the ground */
  { "flat",    { {   0,  90, -90 }, {   0,  90, -90 }, {   0,  90, -90 }, {   0,  90, -90 } } },
  /* front legs standing, back legs crouched */
  { "sit",     { {   0, -40,   0 }, {   0, -40,   0 }, {   0,  40, -40 }, {   0,  40, -40 } } },
  /* knees down and feet pointed out: stretched as tall as possible */
  { "tiptoe",  { {   0, -90,  60 }, {   0, -90,  60 }, {   0, -90,  60 }, {   0, -90,  60 } } },
  /* hips and knees neutral, feet fully extended outward: lying down */
  { "laydown", { {   0,   0,  60 }, {   0,   0,  60 }, {   0,   0,  60 }, {   0,   0,  60 } } },
  /* low sprawl: hips spread 30 deg, femurs sloping UP 20 deg, lower legs vertical. Body about 24 mm up, feet
   * about 62 mm out. Holds the body on the bendy hip brackets (Paul, 2026-11-30; found by hand when the
   * knee directions were still reversed, which is why it was first stored as "knees down"). */
  { "sprawl", { {  30,  20,   0 }, {  30,  20,   0 }, { -30,  20,   0 }, { -30,  20,   0 } } },
};
#define POSE_COUNT (sizeof poses / sizeof poses[0])

/* Smooth motion state: linear interpolation from the angles the joints had when
 * the move started to the target angles, updated every MOVE_TICK_MS. */
static float    move_from[LEG_COUNT][JOINT_COUNT];
static float    move_to[LEG_COUNT][JOINT_COUNT];
static uint32_t move_t0        = 0;
static uint32_t move_duration  = MOVE_DEFAULT_MS;   /* ms, set with t<ms> */
static uint32_t move_last_tick = 0;
static uint8_t  move_active    = 0;

/* Action engine: a list of keyframes played in order, repeated act_repeat times,
 * feet interpolated in Cartesian space with IK solved every servo frame. */
static keyframe_t  act_kf[ACT_MAX_KF];
static keyframe_t  act_pre;                 /* one-off transition into the loop */
static uint8_t     act_count   = 0;
static int8_t      act_idx     = -1;        /* -1 = playing act_pre */
static uint16_t    act_repeat  = 0;
static vec3_t      act_from[LEG_COUNT];
static uint32_t    act_t0      = 0;
static uint32_t    act_last    = 0;
static uint8_t     act_active  = 0;
static const char *act_name    = "";

typedef enum { ACT_BOB = 0, ACT_TWIST, ACT_SWAY, ACT_SURGE, ACT_ROLL, ACT_PITCH, ACT_CIRCLE,
               ACT_WALK_FWD, ACT_WALK_BACK, ACT_WALK_FWD_LONG, ACT_WALK_BACK_LONG,
               ACT_WALK_FWD_FAST, ACT_WALK_BACK_FAST, ACT_TROT_FWD, ACT_TROT_BACK, ACT_HOP, ACT_COUNT } action_t;
static const char *const action_name[ACT_COUNT] = {
  "bob (body up/down)", "twist (yaw)", "sway (left/right)", "surge (fwd/back)",
  "roll", "pitch", "circle (horizontal)", "walk forward (4 cycles)", "walk backward (4 cycles)",
  "walk forward long (20 cycles)", "walk backward long (20 cycles)",
  "walk forward fast (half phase time)", "walk backward fast (half phase time)",
  "trot forward (diagonal pairs, V<ms> sets speed)", "trot backward",
  "hop (crouch, extend fast, soft landing; i<mm> sets height)" };

/* Gait timing at runtime: time for one leg's step. v<ms> changes it. Fast walks
 * use half of it. */
static uint32_t gait_phase_ms = GAIT_PHASE_MS;
/* Stride length at runtime. r<mm> changes it. */
static float    gait_step_mm  = GAIT_STEP_MM;
static uint8_t  drive_eff_pct = 100;    /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 50. measured ground gain: mm moved per mm commanded (feet slip), for W and y */
/* Body height and how far out the feet sit, at runtime. h <height> [out]
 * sets both; the walk and the body actions use them. */
static float    act_height_mm = ACT_HEIGHT_MM;
static float    stance_out_mm = STANCE_OUT_MM;
/* Swing-leg lift at runtime. u<mm> changes it. */
static float    gait_lift_mm  = GAIT_LIFT_MM;
/* Per-leg fore/aft stance offset (mm, + forward of the hip). Filled by
 * stance_auto() at boot, overridden by e<mm>; both subtract body_lean_mm. */
static float    stance_fwd[LEG_COUNT];
static float    body_lean_mm     = BODY_LEAN_MM;
static float    hip_mid_deg      = HIP_SWING_MID_DEG;   /* m<deg> changes it: probe for the real mechanical limit */
static uint8_t  stance_is_auto   = 1;      /* e alone (auto-centred) vs e<mm> (symmetric spread) */
static float    stance_spread_mm = 0.0f;   /* the spread when !stance_is_auto */

/* Demo sequencer: runs these actions back to back. */
static const action_t demo_list[] = { ACT_BOB, ACT_TWIST, ACT_SWAY, ACT_SURGE, ACT_ROLL,
                                      ACT_PITCH, ACT_CIRCLE, ACT_WALK_FWD, ACT_WALK_BACK };
#define DEMO_COUNT   (sizeof demo_list / sizeof demo_list[0])
#define DEMO_CYCLES  2
static uint8_t demo_active = 0;
static uint8_t demo_idx    = 0;
#define WALK_DEFAULT_CYCLES       4
#define WALK_LONG_DEFAULT_CYCLES  20
#define TROT_DEFAULT_CYCLES       10
#define TROT_PHASE_MS             250     /* one pair's step; two phases per cycle. V<ms> changes it */
#define TROT_LIFT_MM              18.0f   /* trot lift: small, the pair is only up for ~half the phase */
static uint32_t trot_phase_ms = TROT_PHASE_MS;
static float    trot_lift_mm  = TROT_LIFT_MM;   /* U<mm> */
static float    trot_press_mm = 5.0f;           /* P<mm>: the supporting pair pushes down this much, against sag */
/* Hop: crouch HOP_CROUCH_MM below standing height, then extend hop_extend_mm
 * above it in a single frame (servos run at their own full speed), hold long
 * enough for them to get there, then bend the knees for a soft landing. */
#define HOP_CROUCH_MM     18.0f
#define HOP_EXTEND_MM     10.0f   /* default; i<mm> changes it. 0 = no extension above standing */
#define HOP_HOLD_MS       150     /* default; time for the servos to reach full extension (takeoff) */
#define HOP_LAND_DIP_MM    6.0f   /* land with knees a little bent, below standing height */
static float    hop_extend_mm = HOP_EXTEND_MM;
static float    hop_crouch_mm = HOP_CROUCH_MM;
static uint32_t hop_hold_ms   = HOP_HOLD_MS;

/* ---- Drive: steerable creep generated one phase at a time -------------------
 * The command is a body motion per "swing unit": sx mm forward, sy mm left,
 * sth deg counter-clockwise. Foot l at body position P_l swings
 *   S_l = (sx, sy) + sth x P_l
 * once per cycle and drifts -S_l/3 per phase while planted, so the body covers
 * 4/3 of the command per cycle. Each phase is built when the previous one ends,
 * so a new command takes effect within one phase. The planted feet's drift is
 * scaled down (f < 1) whenever full drift would push one past its steady-state
 * envelope (+-S/2 per axis): starts, stops and command changes then settle
 * within a cycle instead of dragging a foot. A zero command re-places each foot
 * at the nominal stance and then ends. */
#define DRIVE_SIDESTEP_FRAC  0.5f    /* sidestep swing as a fraction of the stride */
#define DRIVE_STEER_STEP     0.2f    /* q / e: each press adds this much of the max turn rate to the forward walk */
#define DRIVE_STEER_MAX      5       /* presses either way (5 x 0.2 = the full turn rate mixed in) */
static int   (*act_next)(void) = NULL;        /* refills act_kf when the list is exhausted; 0 = finished */
static float   drive_sx, drive_sy, drive_sth;               /* command in effect this phase */
static float   drive_cmd_sx, drive_cmd_sy, drive_cmd_sth;   /* requested; picked up at the next phase */
static float   drive_off[LEG_COUNT][2];      /* each foot's offset from the nominal stance, leg frame: out, fwd */
static uint8_t drive_phase = 0;              /* index into the creep order of the next swing leg */
static float   drive_shift[2] = { 0.0f, 0.0f };   /* body shift in effect, body frame: x fwd, y left (mm) */
static float   body_shift_mm  = 18.0f;        /* Paul's working values 2026-12-14 (h35 55 e40 r40 u40 v300 S18 Y100); was 25. S<mm>: balance margin kept inside the three planted feet while a leg is up. 25 with the power bank on board (Paul 2026-12-12; was 12) */
static float   com_x_mm = 0.0f, com_y_mm = 0.0f;   /* C<x> <y>: where the weight really is, from the body centre (x fwd, y left) */
static uint8_t drive_div      = 1;            /* 2 = fast walk: half the phase time */
static float   drive_goal  = 0.0f;           /* body motion to cover, in cycles of the command; 0 = until stopped */
static float   drive_done  = 0.0f;           /* covered so far */
static uint8_t drive_homing = 0;             /* 1 = on a zero command step every foot back to the stance (n after a walk); 0 = stop with the feet where they are */
#define STOP_SLOW_PCT        150             /* squaring-up phases (n after a walk) take this much of the normal phase time */
#define RECENTRE_MS_PER_MM   40.0f           /* final move of the body back over the stance: time per mm of shift */
static uint8_t  track_on   = 0;              /* 1 = the walk is being steered by T commands (camera tracking on the Pi) */
static uint32_t track_tick = 0;              /* when the last T arrived */
#define TRACK_TIMEOUT_MS     1500            /* no T for this long: stop walking (the Pi program died or the link dropped) */
/* A T that arrives during a walk waits here until the next cycle starts (FL about to step). Taking it in the middle
 * of a cycle, three times a second, made the engine re-place the feet all the time: the robot shuffled at 8-20 mm/s
 * and Paul's verdict was "it just cannot walk when you control it" (2026-12-14). Whole cycles walk like w7. */
static uint8_t  track_pend = 0;
static float    track_pend_sx = 0.0f, track_pend_sth = 0.0f;
/* Continuous walk (K1; Paul 2026-12-18: "the walking needs to be more smooth and continuous, not just discrete
 * powerful steps but fast steps"). The body moves at a steady speed the whole time and the legs swing one after
 * another without the body ever waiting for them: no lean-then-step. Per cycle each foot is on the ground for
 * (100 - GLIDE_SWING_PCT)% of the time moving steadily backwards under the body, and swings forward in the rest.
 * Order as in the stepping walk (back leg then front leg of one side, then the other side), the two legs of a side
 * close together, so that between the sides all four feet are down while the weight crosses over. The balance
 * shift is the stepping walk's (drive_balance) made continuous: the body is kept glide_margin_mm inside the three
 * feet that are down, and starts moving there shortly before a leg lifts. Used for walking forward and back,
 * steered or straight; turning on the spot and sidestepping stay on the stepping walk (their balance needs
 * shifts too large and too quick; see TEAM.md 2026-12-18). */
#ifndef GLIDE_SWING_PCT
#define GLIDE_SWING_PCT      15              /* share of the cycle a foot is in the air */
#endif
#ifndef GLIDE_PAIR
#define GLIDE_PAIR           0.65f           /* the two legs of a side swing this far either side of the pair's middle, in swing times (0.5 = back to back) */
#endif
#ifndef GLIDE_LEAD
#define GLIDE_LEAD           0.06f           /* the balance shift starts this share of a cycle before a leg lifts */
#endif
#define GLIDE_UP             0.25f           /* share of the swing in which the foot is asked up to full height */
#define GLIDE_DOWN           0.30f           /* ... and the share at the end in which it comes down */
#define GLIDE_RAMP_MS        150.0f          /* a full stride of command change is spread over this long */
#ifndef GLIDE_SHIFT_MS
#define GLIDE_SHIFT_MS       40.0f           /* smoothing of the balance shift */
#endif
static uint8_t  glide_sel       = 0;         /* K1: forward/back walking uses the continuous walk; K0: the stepping walk */
static uint32_t glide_cycle_ms  = 1400;      /* one full cycle (all four legs); a swing is 15% of it (210 ms). 1200 was the first try: feet barely left the ground */
static float    glide_margin_mm = 8.0f;      /* simulated at r60, cycle 1200: 12 = steadiest on its feet but the body speed pulses 19..136 mm/s around 55; 8 = 21..95; 4 = 43..57 (nearly even) with only 3 mm of margin */
static float    glide_lift_mm   = 24.0f;     /* a swing lasts 15% of the cycle (180 ms at 1200): 15 mm keeps the joints near what an MG90S can follow (about 600 deg/s) */
static uint8_t  glide_on = 0, glide_rev = 0, glide_ph_ok = 0, glide_air[LEG_COUNT];
static float    glide_ph = 0.75f;            /* 0..1 through the cycle; kept across a stop so the next walk carries on */
static float    glide_c[3];                  /* command in effect (smoothed): sx, sy, sth */
static float    glide_from[LEG_COUNT][2], glide_lift_now = 0.0f;
static vec3_t   glide_pre_from[LEG_COUNT];   /* feet not at the stance when the walk was asked for: where they were */
static uint32_t glide_pre_t0 = 0, glide_pre_ms = 0;   /* ... and the eased move to the stance that comes first (0 = none) */
static uint32_t glide_last = 0;
static uint8_t drive_mode  = 0;              /* single-key piloting: every received char is a drive key */
static uint32_t rx_last    = 0, rx_gap = 0;  /* tick of the previous received char, and the gap before the current one */
#define BT_BAUD 9600                         /* HM-10 factory default; AT+BAUD2 on the module = 38400 */
static uint8_t  servo_live = 0;               /* 0 = outputs off (limp), 1 = pulses on; ~on / ~off */
static uint16_t servo_us[SERVO_COUNT];       /* current pulse width per servo */
static uint8_t  servo_sel = 0;               /* servo addressed by step keys */
static char     cmd_buf[CMD_MAX_LEN + 1];
static uint8_t  cmd_len = 0;
/* Level mode (L): the body is held horizontal from the BNO085's tilt reading. */
static uint8_t  level_state = 0;             /* 0 off, 1 moving to the stance, 2 holding level */
static void     rx_poll(void);
static void     level_tick(void);

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
static void uart_puts(const char *s);
static void uart_printf(const char *fmt, ...);
static void servo_limits(uint8_t idx, uint16_t *lo, uint16_t *hi);
static void servo_set(uint8_t idx, int32_t us);
static void robot_neutral(void);
static float    joint_dir(uint8_t leg, uint8_t joint);
static void     joint_limits_deg(uint8_t leg, uint8_t joint, float *min_deg, float *max_deg);
static uint16_t joint_deg_to_us(uint8_t leg, uint8_t joint, float deg);
static float    joint_us_to_deg(uint8_t leg, uint8_t joint, uint16_t us);
static float    joint_get_deg(uint8_t leg, uint8_t joint);
static void     joint_set_deg(uint8_t leg, uint8_t joint, float deg);
static void     robot_move_to(const float deg[LEG_COUNT][JOINT_COUNT], uint32_t duration_ms);
static void     robot_move_pose(const pose_t *pose);
static void     robot_motion_tick(void);
static void     joints_print(void);
static void     poses_print(void);
static int      round_i(float x);
static int      leg_ik(uint8_t leg, vec3_t target, float out_deg[JOINT_COUNT]);
static vec3_t   leg_fk(uint8_t leg, const float deg[JOINT_COUNT]);
static vec3_t   leg_foot_pos(uint8_t leg);
static void     robot_move_feet(const vec3_t target[LEG_COUNT]);
static void     feet_print(void);
static void     motion_stop(void);
static void     body_feet(const body_pose_t *bp, float height, vec3_t out[LEG_COUNT]);
static void     stance_auto(void);
static void     stance_set(float spread_mm);
static void     stance_apply(void);
static void     stance_print(void);
static void     gait_range_check(void);
static float    gait_lift_allowed(void);
static void     lift_test(uint8_t leg);
static void     act_begin(const char *name, uint16_t repeat);
static void     act_add(const vec3_t feet[LEG_COUNT], uint16_t ms, uint8_t ease);
static void     act_start(void);
static void     act_tick(void);
static void     action_run(action_t a, uint16_t cycles);
static void     actions_print(void);
static void     drive_swing(uint8_t l, float sx, float sy, float sth, float *out, float *fwd);
static float    drive_max_swing(float sx, float sy, float sth);
static void     drive_balance(uint8_t sw);
static int      drive_next(void);
static void     drive_start(float goal_cycles);
static int      glide_suits(float sx, float sy, float sth);
static int      glide_start(float goal_cycles);
static void     glide_tick(void);
static void     drive_set(float sx, float sy, float sth, const char *label);
static void     drive_path(float dist_mm, float turn_deg);
static void     drive_help(void);
static void     drive_key(char c);
static void servo_print(uint8_t idx);
static void servo_print_all(void);
static void cmd_help(void);
static void cmd_execute(const char *line);
static void cmd_feed_char(char c);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void uart_puts(const char *s)
{
  size_t n = strlen(s);
  usb_write(s, (uint32_t)n);
}

static void uart_printf(const char *fmt, ...)
{
  char    buf[192];   /* was 96: G's second line and the stance summary were cut short (Paul 2026-12-14) */
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n > 0)
  {
    if (n > (int)sizeof buf - 1) n = (int)sizeof buf - 1;
    usb_write(buf, (uint32_t)n);
  }
}

/* Set one servo's pulse width in microseconds, clamped to the safe range.
 * Timer tick is 1 us (64 MHz / 64), so compare value == microseconds. */
/* Legal pulse range for one servo: its joint's swing either side of neutral,
 * additionally bounded by the absolute hard limits. */
static void servo_limits(uint8_t idx, uint16_t *lo, uint16_t *hi)
{
  uint8_t leg = 0, joint = 0;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
      if (joint_servo[l][j] == idx) { leg = l; joint = j; }
  float mn, mx;
  joint_limits_deg(leg, joint, &mn, &mx);
  float n = (float)servo_cal[idx].neutral, d = (float)servo_cal[idx].dir;
  float a = n + d * mn * SERVO_US_PER_DEG;
  float b = n + d * mx * SERVO_US_PER_DEG;
  uint16_t l = (uint16_t)round_i(a < b ? a : b);
  uint16_t h = (uint16_t)round_i(a < b ? b : a);
  if (l < SERVO_MIN_US) l = SERVO_MIN_US;
  if (h > SERVO_MAX_US) h = SERVO_MAX_US;
  *lo = l;
  *hi = h;
}

static void servo_set(uint8_t idx, int32_t us)
{
  uint16_t lo, hi;
  if (idx >= SERVO_COUNT) return;
  servo_limits(idx, &lo, &hi);
  if (us < lo) us = lo;
  if (us > hi) us = hi;
  servo_us[idx] = (uint16_t)us;
  if (servo_live) board_servo_write(servos[idx].out, (uint32_t)us);
}

/* Put every servo at its calibrated neutral pose. Safe to call before the
 * PWM outputs are started (the compare registers are simply preloaded). */
static void robot_neutral(void)
{
  for (uint8_t i = 0; i < SERVO_COUNT; i++)
  {
    servo_set(i, servo_cal[i].neutral);
  }
}

static int round_i(float x)
{
  return (x >= 0.0f) ? (int)(x + 0.5f) : (int)(x - 0.5f);
}

/* +1 if a larger pulse moves this joint toward its positive end, else -1. */
static float joint_dir(uint8_t leg, uint8_t joint)
{
  return (float)servo_cal[joint_servo[leg][joint]].dir;
}

/* Legal joint angle range in degrees, from the per-joint-type swing defines. */
static void joint_limits_deg(uint8_t leg, uint8_t joint, float *min_deg, float *max_deg)
{
  switch (joint)
  {
    case JOINT_HIP:
      if (leg == LEG_FL || leg == LEG_FR) { *min_deg = -hip_mid_deg;       *max_deg = HIP_SWING_END_DEG; }
      else                                { *min_deg = -HIP_SWING_END_DEG; *max_deg = hip_mid_deg; }
      break;
    case JOINT_KNEE: *min_deg = -KNEE_SWING_DOWN_DEG; *max_deg = KNEE_SWING_BENT_DEG; break;
    default:         *min_deg = -FOOT_SWING_IN_DEG;   *max_deg = FOOT_SWING_OUT_DEG;  break;
  }
}

/* Joint angle (deg) -> pulse (us), clamped to the calibrated swing. */
static uint16_t joint_deg_to_us(uint8_t leg, uint8_t joint, float deg)
{
  const servo_cal_t *c = &servo_cal[joint_servo[leg][joint]];
  float min_deg, max_deg;
  joint_limits_deg(leg, joint, &min_deg, &max_deg);
  if (deg < min_deg) deg = min_deg;
  if (deg > max_deg) deg = max_deg;
  float us = (float)c->neutral + joint_dir(leg, joint) * deg * SERVO_US_PER_DEG;
  return (uint16_t)round_i(us);
}

/* Pulse (us) -> joint angle (deg). */
static float joint_us_to_deg(uint8_t leg, uint8_t joint, uint16_t us)
{
  const servo_cal_t *c = &servo_cal[joint_servo[leg][joint]];
  return joint_dir(leg, joint) * ((float)us - (float)c->neutral) / SERVO_US_PER_DEG;
}

/* Current joint angle, derived from the pulse actually being output. This stays
 * correct even after the servo-level +/-/p commands are used. */
static float joint_get_deg(uint8_t leg, uint8_t joint)
{
  return joint_us_to_deg(leg, joint, servo_us[joint_servo[leg][joint]]);
}

/* Immediately set one joint to an angle (no interpolation). */
static void joint_set_deg(uint8_t leg, uint8_t joint, float deg)
{
  if (leg >= LEG_COUNT || joint >= JOINT_COUNT) return;
  servo_set(joint_servo[leg][joint], joint_deg_to_us(leg, joint, deg));
}

/* Begin a smooth move of all 12 joints to the given angles over duration_ms.
 * Non-blocking: robot_motion_tick() in the main loop performs the steps. */
static void robot_move_to(const float deg[LEG_COUNT][JOINT_COUNT], uint32_t duration_ms)
{
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float min_deg, max_deg;
      joint_limits_deg(l, j, &min_deg, &max_deg);
      float d = deg[l][j];
      if (d < min_deg) d = min_deg;
      if (d > max_deg) d = max_deg;
      move_from[l][j] = joint_get_deg(l, j);
      move_to[l][j]   = d;
    }
  }
  act_active     = 0;                       /* a pose move replaces any action */
  level_state    = 0;
  move_duration  = (duration_ms == 0) ? 1 : duration_ms;
  move_t0        = HAL_GetTick();
  move_last_tick = move_t0;
  move_active    = 1;
}

static void robot_move_pose(const pose_t *pose)
{
  robot_move_to(pose->deg, move_duration);
}

/* Call continuously from the main loop. Advances an active move one servo
 * frame at a time and snaps exactly onto the target at the end. */
static void robot_motion_tick(void)
{
  act_tick();
  if (track_on && (HAL_GetTick() - track_tick) > TRACK_TIMEOUT_MS)
  {
    track_on = 0;
    track_pend_sx = track_pend_sth = 0.0f; track_pend = 1;      /* stop at the end of this cycle */
    uart_puts("track: no T for 1.5 s, stopping\r\n");
  }
  level_tick();
  if (demo_active && !act_active)
  {
    if (demo_idx >= DEMO_COUNT)
    {
      demo_active = 0;
      uart_puts("demo done\r\n");
    }
    else
    {
      uart_printf("demo %u/%u: ", (unsigned)demo_idx + 1, (unsigned)DEMO_COUNT);
      action_run(demo_list[demo_idx++], DEMO_CYCLES);
    }
  }
  if (!move_active) return;
  uint32_t now = HAL_GetTick();
  if ((now - move_last_tick) < MOVE_TICK_MS) return;
  move_last_tick = now;

  uint32_t elapsed = now - move_t0;
  float    frac    = (elapsed >= move_duration) ? 1.0f : (float)elapsed / (float)move_duration;

  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float d = move_from[l][j] + (move_to[l][j] - move_from[l][j]) * frac;
      joint_set_deg(l, j, d);
    }
  }
  if (frac >= 1.0f)
  {
    move_active = 0;
    uart_puts("move done\r\n");
  }
}

static void joints_print(void)
{
  uart_puts("leg joint  servo   deg   [  min..max ]  pulse\r\n");
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float min_deg, max_deg;
      joint_limits_deg(l, j, &min_deg, &max_deg);
      uint8_t s = joint_servo[l][j];
      uart_printf("%s  %-5s  s%-2u   %4d   [%4d..%4d ]  %4u us\r\n",
                  leg_name[l], joint_name[j], s,
                  round_i(joint_get_deg(l, j)), round_i(min_deg), round_i(max_deg),
                  servo_us[s]);
    }
  }
}

/* ---- Inverse kinematics -------------------------------------------------------
 * Leg frame: x out, y forward, z up, origin at the hip axis (see vec3_t).
 *
 *   th1 = atan2(y, x)                       hip yaw (+ forward)
 *   r   = sqrt(x^2 + y^2) - COXA            horizontal knee->foot distance
 *   d   = sqrt(r^2 + z^2)                   straight-line knee->foot distance
 *   th2 = atan2(z, r) + acos((F^2 + d^2 - T^2) / (2 F d))   femur elevation
 *   th3 = acos((F^2 + T^2 - d^2) / (2 F T)) - pi            tibia rel. femur
 *
 * th2 uses the "knee up" solution (femur above the knee->foot line, tibia
 * folding down), which is the natural insect stance. th3 is 0 when the tibia
 * is in line with the femur and negative as it folds under.
 * The joint angles handed to the servo layer are these minus the *_NEUTRAL_DEG
 * offsets, so 0 always means "servo at calibrated neutral".
 *
 * Returns 0 if the target was reachable, 1 if it had to be pulled onto the
 * reachable sphere (the leg then points at the target, fully extended or
 * fully folded). Joint-limit clamping happens later in the servo layer. */
static int leg_ik(uint8_t leg, vec3_t t, float out_deg[JOINT_COUNT])
{
  (void)leg;   /* all legs share one geometry */
  const float F = FEMUR_LEN_MM, T = TIBIA_LEN_MM;
  int clamped = 0;

  float th1 = atan2f(t.y, t.x);
  float r   = sqrtf(t.x * t.x + t.y * t.y) - COXA_LEN_MM;
  float z   = t.z;
  float d   = sqrtf(r * r + z * z);

  float d_max = F + T - 0.5f;                 /* keep a hair inside the limits so */
  float d_min = fabsf(F - T) + 0.5f;          /* acos() stays well defined        */
  if (d > d_max)
  {
    float k = d_max / d;  r *= k;  z *= k;  d = d_max;  clamped = 1;
  }
  else if (d < d_min)
  {
    if (d < 1e-3f) { r = d_min; z = 0.0f; } else { float k = d_min / d; r *= k; z *= k; }
    d = d_min;  clamped = 1;
  }

  float c2 = (F * F + d * d - T * T) / (2.0f * F * d);
  float c3 = (F * F + T * T - d * d) / (2.0f * F * T);
  if (c2 >  1.0f) c2 =  1.0f;
  if (c2 < -1.0f) c2 = -1.0f;
  if (c3 >  1.0f) c3 =  1.0f;
  if (c3 < -1.0f) c3 = -1.0f;

  float th2 = atan2f(z, r) + acosf(c2);
  float th3 = acosf(c3) - 3.14159265f;

  out_deg[JOINT_HIP]  = th1 * RAD2DEG - HIP_NEUTRAL_DEG;
  out_deg[JOINT_KNEE] = th2 * RAD2DEG - KNEE_NEUTRAL_DEG;
  out_deg[JOINT_FOOT] = th3 * RAD2DEG - FOOT_NEUTRAL_DEG;
  return clamped;
}

/* Forward kinematics: joint angles (servo convention, deg) -> foot tip. */
static vec3_t leg_fk(uint8_t leg, const float deg[JOINT_COUNT])
{
  (void)leg;
  float th1 = (deg[JOINT_HIP]  + HIP_NEUTRAL_DEG)  * DEG2RAD;
  float th2 = (deg[JOINT_KNEE] + KNEE_NEUTRAL_DEG) * DEG2RAD;
  float th3 = (deg[JOINT_FOOT] + FOOT_NEUTRAL_DEG) * DEG2RAD;
  float rr  = COXA_LEN_MM + FEMUR_LEN_MM * cosf(th2) + TIBIA_LEN_MM * cosf(th2 + th3);
  vec3_t p;
  p.x = rr * cosf(th1);
  p.y = rr * sinf(th1);
  p.z = FEMUR_LEN_MM * sinf(th2) + TIBIA_LEN_MM * sinf(th2 + th3);
  return p;
}

/* Where a leg's foot tip is right now, from the pulses being output. */
static vec3_t leg_foot_pos(uint8_t leg)
{
  float deg[JOINT_COUNT];
  for (uint8_t j = 0; j < JOINT_COUNT; j++) deg[j] = joint_get_deg(leg, j);
  return leg_fk(leg, deg);
}

/* Solve IK for all four feet and start a smooth move there. Prints the
 * solution per leg and flags anything that was clamped. */
static void robot_move_feet(const vec3_t target[LEG_COUNT])
{
  float deg[LEG_COUNT][JOINT_COUNT];
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    int reach = leg_ik(l, target[l], deg[l]);
    char flag[JOINT_COUNT + 1] = "   ";
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float mn, mx;
      joint_limits_deg(l, j, &mn, &mx);
      if (deg[l][j] < mn - 0.5f || deg[l][j] > mx + 0.5f) flag[j] = 'L';
    }
    uart_printf("%s  ik(%4d,%4d,%4d) -> hip %4d knee %4d foot %4d %s%s\r\n",
                leg_name[l], round_i(target[l].x), round_i(target[l].y), round_i(target[l].z),
                round_i(deg[l][0]), round_i(deg[l][1]), round_i(deg[l][2]),
                reach ? "REACH " : "", (flag[0] | flag[1] | flag[2]) != ' ' ? "LIMIT" : "");
  }
  robot_move_to(deg, move_duration);
}

static void feet_print(void)
{
  uart_puts("leg   out  fwd   up  (mm)   hip knee foot (deg)\r\n");
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    vec3_t p = leg_foot_pos(l);
    uart_printf("%s   %4d %4d %4d         %4d %4d %4d\r\n", leg_name[l],
                round_i(p.x), round_i(p.y), round_i(p.z),
                round_i(joint_get_deg(l, 0)), round_i(joint_get_deg(l, 1)), round_i(joint_get_deg(l, 2)));
  }
}

/* ---- Action engine ---------------------------------------------------------- */
static void motion_stop(void)
{
  level_state = 0;
  move_active = 0;
  act_active  = 0;
  act_next    = NULL;
  glide_on    = 0;
  glide_ph_ok = 0;
  demo_active = 0;
  track_on    = 0;
  track_pend  = 0;
}

/* Feet positions (leg frames) that keep all four feet planted at the nominal
 * stance while the body takes the given pose. Nominal stance: each foot
 * stance_out_mm outside its hip and stance_fwd[leg] ahead of it, height below.
 *   p_body = R^T (p_world - t),  R = Rz(yaw) Ry(pitch) Rx(roll)
 * then body -> leg frame: out = side*y - W, fwd = x - hip_x, up = z. */
static void body_feet(const body_pose_t *bp, float height, vec3_t out[LEG_COUNT])
{
  float cr = cosf(bp->roll  * DEG2RAD), sr = sinf(bp->roll  * DEG2RAD);
  float cp = cosf(bp->pitch * DEG2RAD), sp = sinf(bp->pitch * DEG2RAD);
  float cy = cosf(bp->yaw   * DEG2RAD), sy = sinf(bp->yaw   * DEG2RAD);
  /* rotation matrix R (body axes expressed in world) */
  float r00 = cy * cp, r01 = cy * sp * sr - sy * cr, r02 = cy * sp * cr + sy * sr;
  float r10 = sy * cp, r11 = sy * sp * sr + cy * cr, r12 = sy * sp * cr - cy * sr;
  float r20 = -sp,     r21 = cp * sr,                r22 = cp * cr;

  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float hip_x = (l == LEG_FL || l == LEG_FR) ?  BODY_HALF_LEN_MM : -BODY_HALF_LEN_MM;
    float side  = (l == LEG_FL || l == LEG_BL) ?  1.0f : -1.0f;       /* +1 left */
    float hip_y = side * BODY_HALF_WID_MM;
    /* foot fixed in the world at the nominal stance */
    float wx = hip_x + stance_fwd[l];
    float wy = hip_y + side * stance_out_mm;
    float wz = -height;
    float vx = wx - bp->dx, vy = wy - bp->dy, vz = wz - bp->dz;
    float bx = r00 * vx + r10 * vy + r20 * vz;      /* R^T v */
    float by = r01 * vx + r11 * vy + r21 * vz;
    float bz = r02 * vx + r12 * vy + r22 * vz;
    out[l].x = side * by - BODY_HALF_WID_MM;
    out[l].y = bx - hip_x;
    out[l].z = bz;
  }
}

/* Put each foot where its hip servo sits in the middle of its calibrated
 * swing. With the swings calibrated on this robot the front hips have most of
 * their travel forward and the back hips most of theirs backward, so this
 * lands in a mild X stance and gives every leg equal room to swing both ways. */
static void stance_auto(void)
{
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float lo, hi;
    joint_limits_deg(l, JOINT_HIP, &lo, &hi);
    float centre = 0.5f * (lo + hi) + HIP_NEUTRAL_DEG;   /* kinematic hip yaw */
    stance_fwd[l] = stance_out_mm * tanf(centre * DEG2RAD) - body_lean_mm;
  }
  stance_is_auto = 1;
}

/* Symmetric X stance: front feet spread_mm ahead of their hips, back feet
 * spread_mm behind. 0 = feet straight out from the hips. */
static void stance_set(float spread_mm)
{
  for (uint8_t l = 0; l < LEG_COUNT; l++)
    stance_fwd[l] = ((l == LEG_FL || l == LEG_FR) ? spread_mm : -spread_mm) - body_lean_mm;
  stance_is_auto   = 0;
  stance_spread_mm = spread_mm;
}

/* Recompute stance_fwd[] after stance_out_mm or body_lean_mm changed. */
static void stance_apply(void)
{
  if (stance_is_auto) stance_auto(); else stance_set(stance_spread_mm);
}

static void stance_print(void)
{
  uart_puts("stance (leg frame, mm)   hip at stance   hip limits\r\n");
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float lo, hi;
    joint_limits_deg(l, JOINT_HIP, &lo, &hi);
    vec3_t p = { stance_out_mm, stance_fwd[l], -act_height_mm };
    float deg[JOINT_COUNT];
    leg_ik(l, p, deg);
    uart_printf("%s  out %3d  fwd %4d       %4d deg       [%4d..%4d ]\r\n",
                leg_name[l], round_i(stance_out_mm), round_i(stance_fwd[l]),
                round_i(deg[JOINT_HIP]), round_i(lo), round_i(hi));
  }
  uart_printf("height %d mm, feet %d out, body lean %d mm fwd, stride %d mm, lift %d mm (%d available here), phase %lu ms\r\n",
              round_i(act_height_mm), round_i(stance_out_mm), round_i(body_lean_mm), round_i(gait_step_mm), round_i(gait_lift_mm),
              round_i(gait_lift_allowed()), (unsigned long)gait_phase_ms);
  uart_printf("trot phase %lu ms, lift %d mm, press %d mm\r\n", (unsigned long)trot_phase_ms, round_i(trot_lift_mm), round_i(trot_press_mm));
}

/* Largest swing lift (<= gait_lift_mm) every knee and foot can reach from the
 * current stance and height. Low and narrow stances run out of knee travel
 * fast: at 20 mm height and 55 mm out the knees give only ~3 mm of lift. */
static float gait_lift_allowed(void)
{
  float lift = gait_lift_mm;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float klo, khi, flo, fhi;
    joint_limits_deg(l, JOINT_KNEE, &klo, &khi);
    joint_limits_deg(l, JOINT_FOOT, &flo, &fhi);
    while (lift > 0.0f)
    {
      vec3_t p = { stance_out_mm, stance_fwd[l], -act_height_mm + lift };
      float deg[JOINT_COUNT];
      int clamped = leg_ik(l, p, deg);
      if (!clamped && deg[JOINT_KNEE] <= khi && deg[JOINT_FOOT] >= flo) break;
      lift -= 1.0f;
    }
  }
  return lift < 0.0f ? 0.0f : lift;
}

/* After a walk's keyframes are built: report the angle range each joint will
 * use over the stride against its calibrated limits, so stance (e), stride (r)
 * and lift (u) can be tuned without guessing. Anything marked * gets clamped by
 * the servo layer: a clipped hip shortens that leg's step, a clipped knee caps
 * how high that foot lifts. */
static void gait_range_check(void)
{
  uart_puts("  leg   hip deg [limits]      knee deg [limits]     foot deg [limits]   (* = clipped)\r\n");
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float mn[JOINT_COUNT] = { 1e9f, 1e9f, 1e9f }, mx[JOINT_COUNT] = { -1e9f, -1e9f, -1e9f };
    for (uint8_t k = 0; k < act_count; k++)
    {
      float deg[JOINT_COUNT];
      leg_ik(l, act_kf[k].feet[l], deg);
      for (uint8_t j = 0; j < JOINT_COUNT; j++)
      {
        if (deg[j] < mn[j]) mn[j] = deg[j];
        if (deg[j] > mx[j]) mx[j] = deg[j];
      }
    }
    uart_printf("  %s ", leg_name[l]);
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float lo, hi;
      joint_limits_deg(l, j, &lo, &hi);
      int clip = (mn[j] < lo - 0.5f) || (mx[j] > hi + 0.5f);
      uart_printf(" %4d..%-4d[%4d..%-4d]%c", round_i(mn[j]), round_i(mx[j]), round_i(lo), round_i(hi), clip ? '*' : ' ');
    }
    uart_puts("\r\n");
  }
}

/* Static lift test: stand at the stance, then lift foot L and hold it. The leg
 * should hang free; if the robot tips onto it, the mass is off-centre. */
static void lift_test(uint8_t leg)
{
  vec3_t feet[LEG_COUNT];
  act_begin("lift test", 1);
  for (uint8_t l = 0; l < LEG_COUNT; l++) { feet[l].x = stance_out_mm; feet[l].y = stance_fwd[l]; feet[l].z = -act_height_mm; }
  for (uint8_t l = 0; l < LEG_COUNT; l++) act_pre.feet[l] = feet[l];
  feet[leg].z += gait_lift_mm;
  act_add(feet, (uint16_t)(gait_phase_ms / 2), 1);
  act_start();
  uart_printf("lift test %s: foot up %d mm\r\n", leg_name[leg], round_i(gait_lift_mm));
}

static void act_begin(const char *name, uint16_t repeat)
{
  level_state = 0;
  move_active = 0;
  act_active  = 0;
  act_next    = NULL;
  act_name   = name;
  act_count  = 0;
  act_repeat = (repeat == 0) ? 1 : repeat;
  /* default transition: go to the neutral stance at action height over move_duration */
  body_pose_t zero = { 0, 0, 0, 0, 0, 0 };
  body_feet(&zero, act_height_mm, act_pre.feet);
  act_pre.ms   = (uint16_t)move_duration;
  act_pre.ease = 1;
}

static void act_add(const vec3_t feet[LEG_COUNT], uint16_t ms, uint8_t ease)
{
  if (act_count >= ACT_MAX_KF) return;
  for (uint8_t l = 0; l < LEG_COUNT; l++) act_kf[act_count].feet[l] = feet[l];
  act_kf[act_count].ms   = (ms == 0) ? 1 : ms;
  act_kf[act_count].ease = ease;
  act_count++;
}

static void act_start(void)
{
  if (act_count == 0) return;
  for (uint8_t l = 0; l < LEG_COUNT; l++) act_from[l] = leg_foot_pos(l);
  act_idx    = -1;
  act_t0     = HAL_GetTick();
  act_last   = act_t0;
  act_active = 1;
  uart_printf("action '%s': %u keyframes x %u, z stops\r\n", act_name, act_count, act_repeat);
}

static void act_tick(void)
{
  if (glide_on) { glide_tick(); return; }
  if (!act_active) return;
  uint32_t now = HAL_GetTick();
  if ((now - act_last) < MOVE_TICK_MS) return;
  act_last = now;

  const keyframe_t *kf = (act_idx < 0) ? &act_pre : &act_kf[act_idx];
  uint32_t elapsed = now - act_t0;
  float    frac    = (elapsed >= kf->ms) ? 1.0f : (float)elapsed / (float)kf->ms;
  float    pos     = kf->ease ? frac * frac * (3.0f - 2.0f * frac) : frac;   /* smoothstep */

  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    vec3_t p;
    p.x = act_from[l].x + (kf->feet[l].x - act_from[l].x) * pos;
    p.y = act_from[l].y + (kf->feet[l].y - act_from[l].y) * pos;
    p.z = act_from[l].z + (kf->feet[l].z - act_from[l].z) * pos;
    float deg[JOINT_COUNT];
    leg_ik(l, p, deg);
    for (uint8_t j = 0; j < JOINT_COUNT; j++) joint_set_deg(l, j, deg[j]);
  }

  if (frac >= 1.0f)
  {
    for (uint8_t l = 0; l < LEG_COUNT; l++) act_from[l] = kf->feet[l];
    act_idx++;
    if (act_idx >= (int8_t)act_count)
    {
      act_idx = 0;
      if (act_next != NULL)
      {
        /* generated action: ask for the next keyframes instead of repeating */
        if (!act_next())
        {
          act_active = 0;
          act_next   = NULL;
          uart_printf("action '%s' done\r\n", act_name);
          return;
        }
      }
      else if (--act_repeat == 0)
      {
        act_active = 0;
        uart_printf("action '%s' done\r\n", act_name);
        return;
      }
    }
    act_t0 = now;
  }
}

/* Swing vector of leg l for a command, in that leg's frame (out, fwd). */
static void drive_swing(uint8_t l, float sx, float sy, float sth, float *out, float *fwd)
{
  float side = (l == LEG_FL || l == LEG_BL) ? 1.0f : -1.0f;                                  /* +1 left */
  float px   = ((l == LEG_FL || l == LEG_FR) ? BODY_HALF_LEN_MM : -BODY_HALF_LEN_MM) + stance_fwd[l];
  float py   = side * (BODY_HALF_WID_MM + stance_out_mm);
  float th   = sth * DEG2RAD;
  float bx   = sx - th * py;          /* body frame, x forward */
  float by   = sy + th * px;          /* body frame, y left    */
  *fwd = bx;
  *out = side * by;
}

/* Longest swing any foot makes for a command (mm). */
static float drive_max_swing(float sx, float sy, float sth)
{
  float m = 0.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    float o, f;
    drive_swing(l, sx, sy, sth, &o, &f);
    float d = sqrtf(o * o + f * f);
    if (d > m) m = d;
  }
  return m;
}

static void drive_foot(uint8_t l, float lift, vec3_t *p)
{
  float side = (l == LEG_FL || l == LEG_BL) ? 1.0f : -1.0f;
  p->x = stance_out_mm  + drive_off[l][0] - side * drive_shift[1];   /* body left = feet right */
  p->y = stance_fwd[l]  + drive_off[l][1] - drive_shift[0];
  p->z = -act_height_mm + lift;
}

/* Set drive_shift so the body centre sits body_shift_mm inside the edge joining
 * the swing leg's two neighbours, using where those feet are right now. The
 * body only moves straight away from that edge, and not at all when the feet
 * already give that much margin. */
static void drive_balance(uint8_t sw)
{
  uint8_t na = (uint8_t)(sw ^ 1), nb = (uint8_t)(sw ^ 2);    /* same end other side, same side other end */
  float px[LEG_COUNT], py[LEG_COUNT];
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    px[l] = ((l == LEG_FL || l == LEG_FR) ? BODY_HALF_LEN_MM : -BODY_HALF_LEN_MM) + stance_fwd[l] + drive_off[l][1];
    py[l] = ((l == LEG_FL || l == LEG_BL) ? 1.0f : -1.0f) * (BODY_HALF_WID_MM + stance_out_mm + drive_off[l][0]);
  }
  float ex = px[na] - px[nb], ey = py[na] - py[nb];
  float nx = -ey, ny = ex, nl = sqrtf(nx * nx + ny * ny);
  if ((px[sw] - px[nb]) * nx + (py[sw] - py[nb]) * ny < 0.0f) { nx = -nx; ny = -ny; }   /* point at the swing leg */
  nx /= nl; ny /= nl;
  float t = body_shift_mm - ((px[nb] - com_x_mm) * nx + (py[nb] - com_y_mm) * ny);     /* wanted margin minus the margin the feet give the centre of mass */
  if (body_shift_mm < 0.5f || t < 0.0f) t = 0.0f;
  if (t > 30.0f) t = 30.0f;
  drive_shift[0] = -t * nx; drive_shift[1] = -t * ny;
}

/* Build the next creep phase (two keyframes) from the current command.
 * Returns 0 when the command is zero and every foot is back at the stance. */
static int drive_next(void)
{
  /* back leg then the front leg on the same side, seen from the direction of travel */
  static const uint8_t order_f[LEG_COUNT] = { LEG_FL, LEG_BR, LEG_FR, LEG_BL };
  static const uint8_t order_r[LEG_COUNT] = { LEG_BL, LEG_FR, LEG_BR, LEG_FL };
  if (track_pend && drive_phase == 0)
  {
    drive_cmd_sx = track_pend_sx; drive_cmd_sy = 0.0f; drive_cmd_sth = track_pend_sth;
    track_pend = 0;
  }
  const uint8_t *order = (drive_cmd_sx < -0.01f) ? order_r : order_f;
  drive_sx = drive_cmd_sx; drive_sy = drive_cmd_sy; drive_sth = drive_cmd_sth;
  int moving = fabsf(drive_sx) > 0.01f || fabsf(drive_sy) > 0.01f || fabsf(drive_sth) > 0.001f;
  vec3_t feet[LEG_COUNT];
  if (moving) drive_homing = 0;
  if (!moving)
  {
    /* Stopping (Paul 2026-12-14: stepping each foot back to the stance after a
     * walk looks unnatural). The feet stay where the last step put them and the
     * body just eases back over the stance; drive_off keeps the stagger and the
     * next walk carries on from it. Only n (drive_homing) steps the feet home. */
    int home = 1;
    for (uint8_t l = 0; l < LEG_COUNT; l++)
      if (fabsf(drive_off[l][0]) > 1.0f || fabsf(drive_off[l][1]) > 1.0f) home = 0;
    if (home || !drive_homing)
    {
      if (fabsf(drive_shift[0]) < 0.5f && fabsf(drive_shift[1]) < 0.5f) { drive_homing = 0; return 0; }
      /* centre the body, then finish: slowly, the time set by how far it has to go
       * (was a fixed 300 ms, which threw the weight across; Paul 2026-12-14) */
      float back_ms = sqrtf(drive_shift[0] * drive_shift[0] + drive_shift[1] * drive_shift[1]) * RECENTRE_MS_PER_MM;
      if (back_ms < 400.0f)  back_ms = 400.0f;
      if (back_ms > 1500.0f) back_ms = 1500.0f;
      drive_shift[0] = drive_shift[1] = 0.0f;
      act_count = 0;
      for (uint8_t l = 0; l < LEG_COUNT; l++) drive_foot(l, 0.0f, &feet[l]);
      act_add(feet, (uint16_t)back_ms, 1);
      return 1;
    }
  }

  uint8_t sw = order[drive_phase];
  float   S[LEG_COUNT][2];
  for (uint8_t l = 0; l < LEG_COUNT; l++) drive_swing(l, drive_sx, drive_sy, drive_sth, &S[l][0], &S[l][1]);

  /* Body advance this phase as a fraction of the nominal S/3: the largest that
   * keeps every planted foot inside +-|S|/2 on each axis, and no further than
   * the goal. At steady state this is 1; after a start or a command change it
   * is smaller for a phase or two while the feet are re-placed. */
  float f = 1.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    if (l == sw) continue;
    for (uint8_t c = 0; c < 2; c++)
    {
      float d = -S[l][c] / 3.0f;                    /* drift at f = 1 */
      if (fabsf(d) < 0.01f) continue;
      float b   = fabsf(S[l][c]) / 2.0f + 0.5f;     /* envelope, with rounding slack */
      float lim = (d > 0.0f) ? (b - drive_off[l][c]) / d : (drive_off[l][c] + b) / -d;
      if (lim < f) f = lim;
    }
  }
  if (f < 0.0f) f = 0.0f;
  if (moving && drive_goal > 0.0f)
  {
    float left = (drive_goal - drive_done) * 4.0f;
    if (left < 0.0f) left = 0.0f;
    if (left < f) f = left;
  }
  drive_done += f / 4.0f;

  float    lift     = gait_lift_allowed();
  uint32_t phase_ms = gait_phase_ms / drive_div;
  if (!moving) phase_ms = phase_ms * STOP_SLOW_PCT / 100;
  if (phase_ms < 8 * MOVE_TICK_MS) phase_ms = 8 * MOVE_TICK_MS;
  float from[2] = { drive_off[sw][0], drive_off[sw][1] };
  float tgt[2]  = { S[sw][0] / 2.0f,  S[sw][1] / 2.0f };      /* ahead of the drift it will see before its next swing */
  int   swing   = fabsf(tgt[0] - from[0]) > 0.5f || fabsf(tgt[1] - from[1]) > 0.5f;

  act_count = 0;
  /* 0. Before the leg lifts, move the body so the weight sits body_shift_mm
   * inside the other three feet (see drive_balance). */
  if (swing)
  {
    float ox = drive_shift[0], oy = drive_shift[1];
    drive_balance(sw);
    if (fabsf(ox - drive_shift[0]) > 0.5f || fabsf(oy - drive_shift[1]) > 0.5f)
    {
      uint32_t lean_ms = phase_ms * 2 / 5;
      if (!moving)                                    /* squaring up: never lean faster than 15 ms per mm */
      {
        float far = sqrtf((ox - drive_shift[0]) * (ox - drive_shift[0]) + (oy - drive_shift[1]) * (oy - drive_shift[1]));
        if ((uint32_t)(far * 15.0f) > lean_ms) lean_ms = (uint32_t)(far * 15.0f);
      }
      for (uint8_t l = 0; l < LEG_COUNT; l++) drive_foot(l, 0.0f, &feet[l]);
      act_add(feet, (uint16_t)lean_ms, 1);
    }
  }
  /* 1-3. swing foot: straight up, across, straight down (a quarter, a half, a
   * quarter of the phase). Planted feet drift their share the whole time, and
   * the balance shift is recomputed for where they are at each keyframe. */
  static const float seg_w[3] = { 0.25f, 0.5f, 0.25f }, seg_h[3] = { 0.15f, 0.85f, 1.0f };
  for (uint8_t k = 0; k < 3; k++)
  {
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      if (l == sw)
      {
        drive_off[l][0] = from[0] + (tgt[0] - from[0]) * seg_h[k];
        drive_off[l][1] = from[1] + (tgt[1] - from[1]) * seg_h[k];
      }
      else
      {
        drive_off[l][0] -= f * S[l][0] / 3.0f * seg_w[k];
        drive_off[l][1] -= f * S[l][1] / 3.0f * seg_w[k];
      }
    }
    if (swing) drive_balance(sw);
    for (uint8_t l = 0; l < LEG_COUNT; l++) drive_foot(l, (l == sw && swing && k < 2) ? lift : 0.0f, &feet[l]);
    act_add(feet, (uint16_t)((float)phase_ms * seg_w[k]), 0);
  }
  drive_phase = (uint8_t)((drive_phase + 1) & 3);

  if (moving && drive_goal > 0.0f && drive_done >= drive_goal - 0.001f)
    drive_cmd_sx = drive_cmd_sy = drive_cmd_sth = 0.0f;   /* goal covered: centre the body, then stop */
  return 1;
}

/* Press (B): lower the body straight down to low_mm with every foot left where
 * it stands, hold, and come back up. For the sticky pad under the body: the
 * walk stops with the feet staggered and they must not slide. */
static void press_run(float low_mm, uint32_t hold_ms)
{
  vec3_t now[LEG_COUNT], down[LEG_COUNT];
  float  drop = 0.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    now[l] = down[l] = leg_foot_pos(l);
    down[l].z = -low_mm;
    drop = fmaxf(drop, fabsf(now[l].z - down[l].z));
  }
  float ms = drop * 30.0f;                         /* 30 ms per mm each way */
  if (ms < 400.0f)  ms = 400.0f;
  if (ms > 2000.0f) ms = 2000.0f;
  act_begin("press", 1);
  for (uint8_t l = 0; l < LEG_COUNT; l++) act_pre.feet[l] = now[l];
  act_pre.ms = MOVE_TICK_MS;
  act_add(down, (uint16_t)ms, 1);
  if (hold_ms) act_add(down, (uint16_t)hold_ms, 0);
  act_add(now, (uint16_t)ms, 1);
  act_start();
}

/* 1 when every foot is where drive_off says a walk left it (body centred) and
 * at least one is off the stance: the stance is staggered, not square. */
static int drive_parked(void)
{
  float sx = drive_shift[0], sy = drive_shift[1];
  int   off = 0, there = 1;
  drive_shift[0] = drive_shift[1] = 0.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    vec3_t want, p = leg_foot_pos(l);
    drive_foot(l, 0.0f, &want);
    if (fabsf(p.x - want.x) > 2.0f || fabsf(p.y - want.y) > 2.0f || fabsf(p.z - want.z) > 2.0f) there = 0;
    if (fabsf(drive_off[l][0]) > 1.0f || fabsf(drive_off[l][1]) > 1.0f) off = 1;
  }
  drive_shift[0] = sx; drive_shift[1] = sy;
  return there && off;
}

/* ---- Continuous walk -------------------------------------------------------- */
/* The continuous walk is used when the command is mostly forward or back. */
static int glide_suits(float sx, float sy, float sth)
{
  float m = drive_max_swing(sx, sy, sth);
  return m > 0.01f && fabsf(sx) >= 0.5f * m && fabsf(sy) <= 0.2f * m;
}

/* Phase at which leg l lifts. Pairs: left side around phase 0, right side around 0.5. */
static float glide_lift_at(uint8_t l)
{
  float sig = (float)GLIDE_SWING_PCT / 100.0f, c = GLIDE_PAIR * sig;
  int   left = (l == LEG_FL || l == LEG_BL), front = (l == LEG_FL || l == LEG_FR);
  int   first = glide_rev ? front : !front;               /* the trailing leg of the side goes first */
  float a = (left ? 0.0f : 0.5f) + (first ? -c : c) - sig / 2.0f;
  return a < 0.0f ? a + 1.0f : a;
}

static void glide_finish(void)
{
  glide_on = 0; glide_ph_ok = 1;
  act_active = 0; act_next = NULL;
  uart_printf("action '%s' done\r\n", act_name);
}

/* Start the continuous walk for the command already in drive_cmd_*. Feet that are neither where the last walk
 * left them nor at the plain stance are first moved to the stance (as the stepping walk does). */
static int glide_start(float goal_cycles)
{
  float sx = drive_shift[0], sy = drive_shift[1];
  uint8_t rev = (drive_cmd_sx < -0.01f);
  drive_shift[0] = drive_shift[1] = 0.0f;
  if (!drive_parked())
  {
    float keep[LEG_COUNT][2], far = 0.0f;
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      vec3_t want, p = leg_foot_pos(l);
      keep[l][0] = drive_off[l][0]; keep[l][1] = drive_off[l][1];
      drive_off[l][0] = drive_off[l][1] = 0.0f;
      drive_foot(l, 0.0f, &want);
      far = fmaxf(far, fmaxf(fabsf(p.x - want.x), fmaxf(fabsf(p.y - want.y), fabsf(p.z - want.z))));
    }
    (void)keep; (void)sx; (void)sy;
    glide_pre_ms = 0;
    if (far > 2.0f)
    {
      for (uint8_t l = 0; l < LEG_COUNT; l++) glide_pre_from[l] = leg_foot_pos(l);
      glide_pre_t0 = HAL_GetTick(); glide_pre_ms = move_duration ? move_duration : 1;
    }
    glide_ph_ok = 0;
  }
  else glide_pre_ms = 0;
  if (!glide_ph_ok || rev != glide_rev) glide_ph = 0.75f;   /* all four feet down, the left side about to step */
  glide_rev = rev; glide_ph_ok = 0;
  level_state = 0; move_active = 0;
  act_name = "drive"; act_count = 0; act_repeat = 1;
  act_next = drive_next; act_active = 1;                     /* "a walk is running", as every other part of the program asks it */
  glide_c[0] = glide_c[1] = glide_c[2] = 0.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++) glide_air[l] = 0;
  glide_lift_now = fminf(glide_lift_mm, gait_lift_allowed());
  drive_goal = goal_cycles; drive_done = 0.0f; drive_homing = 0;
  glide_last = HAL_GetTick();
  glide_on = 1;
  uart_printf("action 'drive': continuous walk, cycle %lu ms, lift %d mm, z stops\r\n", (unsigned long)glide_cycle_ms, round_i(glide_lift_now));
  return 1;
}

static void glide_tick(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - glide_last) < MOVE_TICK_MS) return;
  float dt = (float)(now - glide_last);
  glide_last = now;
  if (dt > 100.0f) dt = 100.0f;

  if (glide_pre_ms)
  {
    float fr = (float)(now - glide_pre_t0) / (float)glide_pre_ms;
    if (fr >= 1.0f) { fr = 1.0f; glide_pre_ms = 0; }
    float e = fr * fr * (3.0f - 2.0f * fr);
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      vec3_t w, p; float deg[JOINT_COUNT];
      drive_foot(l, 0.0f, &w);
      p.x = glide_pre_from[l].x + (w.x - glide_pre_from[l].x) * e;
      p.y = glide_pre_from[l].y + (w.y - glide_pre_from[l].y) * e;
      p.z = glide_pre_from[l].z + (w.z - glide_pre_from[l].z) * e;
      leg_ik(l, p, deg);
      for (uint8_t j = 0; j < JOINT_COUNT; j++) joint_set_deg(l, j, deg[j]);
    }
    return;
  }

  if (track_pend) { drive_cmd_sx = track_pend_sx; drive_cmd_sy = 0.0f; drive_cmd_sth = track_pend_sth; track_pend = 0; }   /* steering is taken at once: the feet are re-aimed in the air */
  const float sig = (float)GLIDE_SWING_PCT / 100.0f, dph = dt / (float)glide_cycle_ms;
  int moving = fabsf(drive_cmd_sx) > 0.01f || fabsf(drive_cmd_sy) > 0.01f || fabsf(drive_cmd_sth) > 0.001f;
  int want   = moving && glide_suits(drive_cmd_sx, drive_cmd_sy, drive_cmd_sth) && ((drive_cmd_sx < -0.01f) == glide_rev);
  float slow = 1.0f;
  if (drive_goal > 0.0f)
  {
    float left = drive_goal - drive_done;
    if (left <= 0.0005f) { drive_cmd_sx = drive_cmd_sy = drive_cmd_sth = 0.0f; moving = 0; want = 0; slow = 0.0f; }
    else { slow = left / 0.10f; if (slow > 1.0f) slow = 1.0f; if (slow < 0.12f) slow = 0.12f; }      /* ease up to the end of a measured walk */
  }

  /* the command in effect follows the wanted one at a limited rate */
  {
    float d[3] = { (want ? drive_cmd_sx : 0.0f) - glide_c[0], (want ? drive_cmd_sy : 0.0f) - glide_c[1], (want ? drive_cmd_sth : 0.0f) - glide_c[2] };
    float m = drive_max_swing(d[0], d[1], d[2]), step = gait_step_mm * dt / GLIDE_RAMP_MS;
    float k = (m > step) ? step / m : 1.0f;
    for (uint8_t i = 0; i < 3; i++) glide_c[i] += d[i] * k;
  }
  float cmax = drive_max_swing(glide_c[0], glide_c[1], glide_c[2]);
  int   any_air = glide_air[0] | glide_air[1] | glide_air[2] | glide_air[3];

  if (!want && !any_air && cmax < 0.3f)
  {
    /* standing on four feet with nothing left to do: bring the body back over the stance, then end */
    glide_c[0] = glide_c[1] = glide_c[2] = 0.0f;
    float far = sqrtf(drive_shift[0] * drive_shift[0] + drive_shift[1] * drive_shift[1]), step = 0.06f * dt;
    if (far <= step) drive_shift[0] = drive_shift[1] = 0.0f;
    else { drive_shift[0] -= drive_shift[0] / far * step; drive_shift[1] -= drive_shift[1] / far * step; }
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      vec3_t p; float deg[JOINT_COUNT];
      drive_foot(l, 0.0f, &p); leg_ik(l, p, deg);
      for (uint8_t j = 0; j < JOINT_COUNT; j++) joint_set_deg(l, j, deg[j]);
    }
    if (far <= step)
    {
      if (moving)       /* a command this walk does not do (turn on the spot, sidestep, the other direction): hand over */
      {
        glide_on = 0; glide_ph_ok = 1; act_active = 0; act_next = NULL;
        drive_start(0.0f);
      }
      else glide_finish();
    }
    return;
  }

  float S[LEG_COUNT][2], u[LEG_COUNT];
  for (uint8_t l = 0; l < LEG_COUNT; l++) drive_swing(l, glide_c[0], glide_c[1], glide_c[2], &S[l][0], &S[l][1]);

  /* the clock: runs while walking, and to bring a foot that is in the air down; never starts a step when stopping */
  if (want || any_air)
  {
    float ph = glide_ph + dph;
    if (ph >= 1.0f) ph -= 1.0f;
    int lifting = 0;
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      float x = ph - glide_lift_at(l); if (x < 0.0f) x += 1.0f;
      if (x < sig && !glide_air[l]) lifting = 1;
    }
    if (want || !lifting) glide_ph = ph;
  }
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    u[l] = glide_ph - glide_lift_at(l); if (u[l] < 0.0f) u[l] += 1.0f;
    if (u[l] < sig && !glide_air[l])
    {
      if (want) { glide_air[l] = 1; glide_from[l][0] = drive_off[l][0]; glide_from[l][1] = drive_off[l][1]; }
    }
    else if (u[l] >= sig && glide_air[l])
    {
      glide_air[l] = 0;
      drive_off[l][0] = S[l][0] / 2.0f; drive_off[l][1] = S[l][1] / 2.0f;
    }
  }

  /* Body speed as a share of the command: full, unless a planted foot would run out of reach before its turn to
   * step comes (after a start, or when the command changed). Reach: half a stride either side of the stance. */
  float f = 1.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    if (glide_air[l]) continue;
    float ttl = 1.0f - u[l];                                  /* cycles until this foot lifts */
    for (uint8_t c = 0; c < 2; c++)
    {
      float d = -S[l][c] / (1.0f - sig) * ttl;                /* how far it would drift until then */
      if (fabsf(d) < 0.01f) continue;
      float b   = ((c == 1) ? gait_step_mm / 2.0f : fmaxf(fabsf(S[l][c]) / 2.0f, gait_step_mm / 4.0f)) + 0.5f;
      float lim = (d > 0.0f) ? (b - drive_off[l][c]) / d : (drive_off[l][c] + b) / -d;
      if (lim < f) f = lim;
    }
  }
  if (f < 0.0f) f = 0.0f;
  f *= slow;
  if (moving) drive_done += f * dph * cmax / fmaxf(drive_max_swing(drive_cmd_sx, drive_cmd_sy, drive_cmd_sth), 0.01f);

  float lift[LEG_COUNT];
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    lift[l] = 0.0f;
    if (!glide_air[l])
    {
      drive_off[l][0] -= f * S[l][0] / (1.0f - sig) * dph;
      drive_off[l][1] -= f * S[l][1] / (1.0f - sig) * dph;
      continue;
    }
    /* swing: from where it lifted to half a stride ahead of the stance, leaving and meeting the ground at the
     * ground's own speed (no scuffing). Up first, then across, then down: the foot is asked to be at full height
     * after a quarter of the swing and stays there until the last 30%, and it only travels forward in between.
     * (First version, a sine-squared arc with the travel spread over the whole swing: on the robot "the feet
     * barely got off the ground, it seemed more like a shuffle", Paul 2026-12-18. A swing is under 0.25 s and
     * the servo needs a good part of that just to get going, so the height has to be asked for early.) */
    float s = u[l] / sig, w = s * (1.0f - s) * (1.0f - 2.0f * s);
    float q = (s - GLIDE_UP) / (1.0f - GLIDE_UP - GLIDE_DOWN / 2.0f); if (q < 0.0f) q = 0.0f; if (q > 1.0f) q = 1.0f;
    float h = q * q * (3.0f - 2.0f * q);
    float z = (s < GLIDE_UP) ? s / GLIDE_UP : (s > 1.0f - GLIDE_DOWN) ? (1.0f - s) / GLIDE_DOWN : 1.0f;
    z = z * z * (3.0f - 2.0f * z);
    for (uint8_t c = 0; c < 2; c++)
      drive_off[l][c] = glide_from[l][c] + (S[l][c] / 2.0f - glide_from[l][c]) * h - f * S[l][c] * sig / (1.0f - sig) * w;
    lift[l] = glide_lift_now * z;
  }

  /* Balance: the smallest body shift that keeps the weight glide_margin_mm inside the line joining the two
   * neighbours of the leg that is up, and that is already on its way there for a leg about to lift. */
  {
    float px[LEG_COUNT], py[LEG_COUNT], sx = 0.0f, sy = 0.0f;
    float cn[LEG_COUNT][2], cp[LEG_COUNT][2], cr[LEG_COUNT]; uint8_t nc = 0;
    for (uint8_t l = 0; l < LEG_COUNT; l++)
    {
      px[l] = ((l == LEG_FL || l == LEG_FR) ? BODY_HALF_LEN_MM : -BODY_HALF_LEN_MM) + stance_fwd[l] + drive_off[l][1];
      py[l] = ((l == LEG_FL || l == LEG_BL) ? 1.0f : -1.0f) * (BODY_HALF_WID_MM + stance_out_mm + drive_off[l][0]);
    }
    for (uint8_t l = 0; l < LEG_COUNT && glide_margin_mm >= 0.5f; l++)
    {
      uint8_t na = (uint8_t)(l ^ 1), nb = (uint8_t)(l ^ 2);
      float r;
      if (glide_air[l]) r = glide_margin_mm;
      else
      {
        float before = 1.0f - u[l], after = u[l] - sig, near = (before < after) ? before : after;
        r = glide_margin_mm * (1.0f - near / GLIDE_LEAD);
      }
      if (r < -2.0f * glide_margin_mm || glide_air[na] || glide_air[nb]) continue;
      float ex = px[na] - px[nb], ey = py[na] - py[nb];
      float nx = -ey, ny = ex, nl = sqrtf(nx * nx + ny * ny);
      if (nl < 1.0f) continue;
      if ((px[l] - px[nb]) * nx + (py[l] - py[nb]) * ny > 0.0f) { nx = -nx; ny = -ny; }   /* point away from the leg */
      cn[nc][0] = nx / nl; cn[nc][1] = ny / nl; cp[nc][0] = px[nb]; cp[nc][1] = py[nb]; cr[nc] = r; nc++;
    }
    for (uint8_t it = 0; it < 6; it++)
      for (uint8_t i = 0; i < nc; i++)
      {
        float d = (com_x_mm + sx - cp[i][0]) * cn[i][0] + (com_y_mm + sy - cp[i][1]) * cn[i][1];
        if (d < cr[i]) { sx += (cr[i] - d) * cn[i][0]; sy += (cr[i] - d) * cn[i][1]; }
      }
    float far = sqrtf(sx * sx + sy * sy);
    if (far > 30.0f) { sx *= 30.0f / far; sy *= 30.0f / far; }
    float a = dt / GLIDE_SHIFT_MS; if (a > 1.0f) a = 1.0f;
    drive_shift[0] += (sx - drive_shift[0]) * a;
    drive_shift[1] += (sy - drive_shift[1]) * a;
  }

  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    vec3_t p; float deg[JOINT_COUNT];
    drive_foot(l, lift[l], &p); leg_ik(l, p, deg);
    for (uint8_t j = 0; j < JOINT_COUNT; j++) joint_set_deg(l, j, deg[j]);
  }
}

/* Start the drive from the nominal stance. goal_cycles 0 = run until the
 * command is set to zero (drive mode); otherwise cover that many cycles of the
 * command, then square up and stop. */
static void drive_start(float goal_cycles)
{
  glide_on = 0;
  if (glide_sel && !drive_homing && glide_suits(drive_cmd_sx, drive_cmd_sy, drive_cmd_sth) && glide_start(goal_cycles)) return;
  glide_ph_ok = 0;
  act_begin("drive", 1);
  drive_shift[0] = drive_shift[1] = 0.0f;
  if (drive_parked())
  {
    /* the feet are still where the last walk left them: carry on from there */
    for (uint8_t l = 0; l < LEG_COUNT; l++) drive_foot(l, 0.0f, &act_pre.feet[l]);
  }
  else
  {
    for (uint8_t l = 0; l < LEG_COUNT; l++) drive_off[l][0] = drive_off[l][1] = 0.0f;
    drive_phase = 0;
  }
  drive_goal  = goal_cycles;
  drive_done  = 0.0f;
  /* transition to the stance: a single frame when the feet are already there */
  float far = 0.0f;
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    vec3_t p = leg_foot_pos(l);
    far = fmaxf(far, fmaxf(fabsf(p.x - act_pre.feet[l].x), fmaxf(fabsf(p.y - act_pre.feet[l].y), fabsf(p.z - act_pre.feet[l].z))));
  }
  if (far < 2.0f) act_pre.ms = MOVE_TICK_MS;
  if (!drive_next()) { drive_homing = 0; return; }
  act_next = drive_next;
  act_start();
}

/* Set the drive command, scaled down so no foot swings more than the stride,
 * and start the drive if it is not already running. */
static void drive_set(float sx, float sy, float sth, const char *label)
{
  float m = drive_max_swing(sx, sy, sth);
  drive_div = 1;
  if (m > gait_step_mm) { float k = gait_step_mm / m; sx *= k; sy *= k; sth *= k; }
  drive_cmd_sx = sx; drive_cmd_sy = sy; drive_cmd_sth = sth;
  int moving = fabsf(sx) > 0.01f || fabsf(sy) > 0.01f || fabsf(sth) > 0.001f;
  uart_printf("drive: %s  (%d mm fwd, %d mm left, %d deg per cycle)\r\n", label,
              round_i(4.0f * sx / 3.0f), round_i(4.0f * sy / 3.0f), round_i(4.0f * sth / 3.0f));
  if (moving && !(act_active && act_next == drive_next)) drive_start(0.0f);
}

/* Open-loop path: move the body dist_mm forward (negative = back) while
 * turning turn_deg (positive = left), in as few cycles as the stride allows. */
static void drive_path(float dist_mm, float turn_deg)
{
  int   gl  = glide_sel && glide_suits(dist_mm, 0.0f, turn_deg);
  float k   = (gl ? (100.0f - (float)GLIDE_SWING_PCT) : 75.0f) / (float)drive_eff_pct;   /* stepping walk: the body covers 4/3 of a swing unit a cycle; continuous: 1/(1 - swing share); / efficiency */
  float tsx = dist_mm * k, tsth = turn_deg * k;
  float m   = drive_max_swing(tsx, 0.0f, tsth);
  int   n   = (int)ceilf(m / gait_step_mm - 0.001f);
  if (n < 1) n = 1;
  if (n > 1000) n = 1000;
  drive_div = 1;
  drive_cmd_sx = tsx / (float)n; drive_cmd_sy = 0.0f; drive_cmd_sth = tsth / (float)n;
  uart_printf("path: %d mm, %d deg at %u%% gain: %d cycles of %d mm / %d deg (longest step %d mm), about %lu s\r\n",
              round_i(dist_mm), round_i(turn_deg), drive_eff_pct, n, round_i(dist_mm / (float)n), round_i(turn_deg / (float)n),
              round_i(m / (float)n), (unsigned long)(gl ? ((uint32_t)(n + 1) * glide_cycle_ms / 1000) : ((uint32_t)(n + 1) * 4 * gait_phase_ms / 1000)));
  drive_start((float)n);
}

static void drive_help(void)
{
  uart_puts("drive mode: single keys, no Enter\r\n"
            "  w / s   forward / back          a / d   turn left / right in place\r\n"
            "  q / e   steer left / right while walking forward: each press bends the path more (5 steps), w straightens\r\n"
            "  z / c   sidestep left / right\r\n"
            "  x or space  stop (feet stay put; n squares up)   - / +   slower / faster\r\n"
            "  ?  this list      Enter or Esc  leave drive mode\r\n");
}

static void drive_key(char c)
{
  /* Steering while walking (Paul 2026-12-14: manoeuvre inside the gait, not walk-stop-turn): q and e work like a
   * steering wheel. Each press bends the forward walk one notch more to that side; w straightens it. */
  static int8_t steer = 0;                               /* + = left */
  static char   label[40];
  float D = gait_step_mm;
  float T = D / drive_max_swing(0.0f, 0.0f, 1.0f);      /* deg per swing unit that uses the whole stride */
  switch (c)
  {
    case 'w': steer = 0; drive_set( D, 0.0f, 0.0f, "forward");   break;
    case 's': steer = 0; drive_set(-D, 0.0f, 0.0f, "back");      break;
    case 'a': steer = 0; drive_set(0.0f, 0.0f,  T, "turn left"); break;
    case 'd': steer = 0; drive_set(0.0f, 0.0f, -T, "turn right"); break;
    case 'q':
    case 'e':
      steer += (c == 'q') ? 1 : -1;
      if (steer >  DRIVE_STEER_MAX) steer =  DRIVE_STEER_MAX;
      if (steer < -DRIVE_STEER_MAX) steer = -DRIVE_STEER_MAX;
      if (steer == 0) snprintf(label, sizeof label, "forward, straight");
      else            snprintf(label, sizeof label, "forward, steering %s %d of %d", steer > 0 ? "left" : "right", steer > 0 ? steer : -steer, DRIVE_STEER_MAX);
      drive_set(D, 0.0f, (float)steer * DRIVE_STEER_STEP * T, label);
      break;
    case 'z': steer = 0; drive_set(0.0f,  DRIVE_SIDESTEP_FRAC * D, 0.0f, "sidestep left");  break;
    case 'c': steer = 0; drive_set(0.0f, -DRIVE_SIDESTEP_FRAC * D, 0.0f, "sidestep right"); break;
    case 'x':
    case ' ': steer = 0; drive_set(0.0f, 0.0f, 0.0f, "stop"); break;
    case '-':
      gait_phase_ms = gait_phase_ms * 5 / 4;
      if (gait_phase_ms > 2000) gait_phase_ms = 2000;
      uart_printf("drive: phase %lu ms\r\n", (unsigned long)gait_phase_ms);
      break;
    case '+':
    case '=':
      gait_phase_ms = gait_phase_ms * 4 / 5;
      if (gait_phase_ms < 100) gait_phase_ms = 100;
      uart_printf("drive: phase %lu ms\r\n", (unsigned long)gait_phase_ms);
      break;
    case '?': drive_help(); break;
    case '\r':
    case '\n':
      if (rx_gap < 200) break;    /* CR/LF glued to a key or to the D command: terminals and phone apps send them */
      /* fall through */
    case 0x1B:
      steer = 0;
      drive_cmd_sx = drive_cmd_sy = drive_cmd_sth = 0.0f;
      drive_mode = 0;
      uart_puts("drive mode off: line commands again (D to return)\r\n");
      break;
    default: break;
  }
}

/* Build and start one of the predefined actions. */
static void action_run(action_t a, uint16_t cycles)
{
  vec3_t feet[LEG_COUNT];

  if (a == ACT_HOP)
  {
    /* Heights are body heights (positive). The feet stay at the stance x,y so
     * the push is straight down. Extension is limited by leg reach at this
     * stance width: z_max = sqrt((F+T)^2 - (out-C)^2). */
    float r      = stance_out_mm - COXA_LEN_MM;
    float zmax   = sqrtf((FEMUR_LEN_MM + TIBIA_LEN_MM - 1.0f) * (FEMUR_LEN_MM + TIBIA_LEN_MM - 1.0f) - r * r) - 2.0f;
    float h_std  = act_height_mm;
    float h_low  = h_std - hop_crouch_mm;   if (h_low < 12.0f) h_low = 12.0f;
    float h_ext  = h_std + hop_extend_mm;   if (h_ext > zmax)  h_ext = zmax;
    float h_land = h_std - HOP_LAND_DIP_MM;

    act_begin(action_name[a], cycles);
    for (uint8_t l = 0; l < LEG_COUNT; l++) { feet[l].x = stance_out_mm; feet[l].y = stance_fwd[l]; feet[l].z = -h_low; }
    act_add(feet, 400, 1);                    /* crouch, eased */
    act_add(feet, 150, 0);                    /* settle */
    for (uint8_t l = 0; l < LEG_COUNT; l++) feet[l].z = -h_ext;
    act_add(feet, MOVE_TICK_MS, 0);           /* extend: commanded in one frame, servos at full speed */
    act_add(feet, (uint16_t)hop_hold_ms, 0);  /* hold extended through takeoff */
    for (uint8_t l = 0; l < LEG_COUNT; l++) feet[l].z = -h_land;
    act_add(feet, 100, 0);                    /* bend knees to catch the landing */
    for (uint8_t l = 0; l < LEG_COUNT; l++) feet[l].z = -h_std;
    act_add(feet, 400, 1);                    /* recover to standing, eased */
    act_start();
    uart_printf("hop: crouch %d -> extend %d (hold %lu ms) -> land %d -> stand %d mm; reach limit %d, stroke %d mm\r\n",
                round_i(h_low), round_i(h_ext), (unsigned long)hop_hold_ms, round_i(h_land), round_i(h_std),
                round_i(zmax), round_i(h_ext - h_low));
    gait_range_check();
    return;
  }

  if (a == ACT_TROT_FWD || a == ACT_TROT_BACK)
  {
    /* Trot: diagonal pairs move together. Pair A = FL+BR, pair B = FR+BL.
     * Two phases per cycle, two keyframes per phase (lift to mid-stride, lower
     * to the end), all linear so the body keeps a constant speed. While a pair
     * is in the air the body rests on the other diagonal, which runs through
     * the body centre, so a trot is only "balanced" because each phase is
     * short: the body starts to rock about the support diagonal and the
     * landing pair catches it. Hence the separate, short phase time, and a
     * smaller lift than the creep.
     *   swing pair:  y goes -D/2 -> +D/2 (up at mid), stance pair: +D/2 -> -D/2
     * so the body advances D per phase, 2D per cycle, and every foot nets 0. */
    uint8_t  forward  = (a == ACT_TROT_FWD);
    uint32_t phase_ms = trot_phase_ms;
    if (phase_ms < 2 * MOVE_TICK_MS) phase_ms = 2 * MOVE_TICK_MS;
    float D = forward ? gait_step_mm : -gait_step_mm;
    float lift_want = trot_lift_mm;
    float lift = gait_lift_allowed();
    if (lift > lift_want) lift = lift_want;
    if (lift < lift_want)
      uart_printf("trot lift limited to %d mm by knee/foot range at height %d, feet %d out\r\n",
                  round_i(lift), round_i(act_height_mm), round_i(stance_out_mm));

    const uint8_t pairA[2] = { LEG_FL, LEG_BR }, pairB[2] = { LEG_FR, LEG_BL };
    float y[LEG_COUNT];
    y[LEG_FL] = y[LEG_BR] = -D / 2.0f;     /* A about to swing */
    y[LEG_FR] = y[LEG_BL] =  D / 2.0f;     /* B just landed    */

    act_begin(action_name[a], cycles);
    for (uint8_t l = 0; l < LEG_COUNT; l++) { act_pre.feet[l].x = stance_out_mm; act_pre.feet[l].y = stance_fwd[l] + y[l]; act_pre.feet[l].z = -act_height_mm; }

    /* swing pair: straight up, across, straight down (a quarter, a half, a
     * quarter of the phase) so the feet land without sliding; the stance pair
     * moves back at a steady speed the whole time. */
    static const float tw[3] = { 0.25f, 0.5f, 0.25f }, th[3] = { 0.15f, 0.70f, 0.15f };
    for (uint8_t ph = 0; ph < 2; ph++)
    {
      const uint8_t *sw = (ph == 0) ? pairA : pairB;
      const uint8_t *st = (ph == 0) ? pairB : pairA;
      for (uint8_t k = 0; k < 3; k++)
      {
        for (uint8_t i = 0; i < 2; i++)
        {
          y[sw[i]] += D * th[k];  feet[sw[i]].x = stance_out_mm;  feet[sw[i]].y = stance_fwd[sw[i]] + y[sw[i]];  feet[sw[i]].z = -act_height_mm + ((k < 2) ? lift : 0.0f);
          y[st[i]] -= D * tw[k];  feet[st[i]].x = stance_out_mm;  feet[st[i]].y = stance_fwd[st[i]] + y[st[i]];  feet[st[i]].z = -act_height_mm - trot_press_mm;
        }
        act_add(feet, (uint16_t)((float)phase_ms * tw[k]), 0);
      }
    }
    act_start();
    gait_range_check();
    return;
  }

  if (a >= ACT_WALK_FWD && a <= ACT_WALK_BACK_FAST)
  {
    /* The walks run on the drive engine: one leg at a time, order FL, BR, FR,
     * BL, the body shifting away from each leg before it lifts (S<mm>). */
    uint8_t forward = (a == ACT_WALK_FWD || a == ACT_WALK_FWD_LONG || a == ACT_WALK_FWD_FAST);
    drive_div    = (a == ACT_WALK_FWD_FAST || a == ACT_WALK_BACK_FAST) ? 2 : 1;
    drive_cmd_sx = forward ? gait_step_mm : -gait_step_mm;
    drive_cmd_sy = drive_cmd_sth = 0.0f;
    drive_start((float)cycles);
    act_name = action_name[a];
    gait_range_check();
    return;
  }

  /* Body oscillations with the feet planted: 8 keyframes per sine cycle. */
  act_begin(action_name[a], cycles);
  if (a == ACT_CIRCLE)
  {
    /* The circle is centred on the neutral stance. Its first keyframe (45 deg)
     * is not at the centre, so the transition move goes to the circle's start
     * point (0 fwd, +R left) instead of to neutral; then every lap is a true
     * circle around neutral, equal travel left and right. */
    body_pose_t start = { 0, 0, 0, 0, 0, 0 };
    start.dy = CIRCLE_RAD_MM;
    body_feet(&start, act_height_mm, act_pre.feet);
  }
  for (uint8_t k = 1; k <= 8; k++)
  {
    float ph = 2.0f * 3.14159265f * (float)k / 8.0f;
    float s = sinf(ph), c = cosf(ph);
    body_pose_t bp = { 0, 0, 0, 0, 0, 0 };
    switch (a)
    {
      case ACT_BOB:    bp.dz    = BOB_AMP_MM    * s; break;
      case ACT_TWIST:  bp.yaw   = TWIST_AMP_DEG * s; break;
      case ACT_SWAY:   bp.dy    = SWAY_AMP_MM   * s; break;
      case ACT_SURGE:  bp.dx    = SURGE_AMP_MM  * s; break;
      case ACT_ROLL:   bp.roll  = ROLL_AMP_DEG  * s; break;
      case ACT_PITCH:  bp.pitch = PITCH_AMP_DEG * s; break;
      case ACT_CIRCLE: bp.dx = CIRCLE_RAD_MM * s; bp.dy = CIRCLE_RAD_MM * c; break;   /* centred on neutral */
      default: break;
    }
    body_feet(&bp, act_height_mm, feet);
    act_add(feet, ACT_PERIOD_MS / 8, 0);
  }
  act_start();
}

/* ---- Cute moves (q<n> [cycles]) ----------------------------------------------
 * Scripted poses for filming. All feet stay planted except the waving paw and
 * the tippy taps. Every move finishes by returning to the standing stance. */
static uint16_t cute_left = 0;
static const char *const cute_name[] = { "wave", "sit and wave", "bow", "push-ups", "wiggle",
                                         "sit", "head tilt", "dance", "tippy taps", "sit and stay" };
/* Sit and stay (q10; Paul 2026-12-18: the walk back from a pickup should "finish with the sit, so you can easily
 * grab the airpod from underneath the sticky pad"): nose up, tail down, and held until the next command. */
#ifndef SIT_PITCH_DEG
#define SIT_PITCH_DEG  -22.0f    /* negative = nose up. Simulated on rev E at h25 55: front hips 52 mm up, body centre 35, back hips 18; every joint inside its range (front foot joint 64 of 80 deg) */
#define SIT_DZ_MM       10.0f    /* body centre raised by this much */
#define SIT_DX_MM       -4.0f    /* and moved back */
#endif
#define CUTE_COUNT (sizeof cute_name / sizeof cute_name[0])

/* Called when the keyframe list has played: replay it, then stand, then stop. */
static int cute_next(void)
{
  if (cute_left > 1) { cute_left--; return 1; }
  if (cute_left == 0) return 0;
  cute_left = 0;
  body_pose_t zero = { 0, 0, 0, 0, 0, 0 };
  vec3_t feet[LEG_COUNT];
  body_feet(&zero, act_height_mm, feet);
  act_count = 0;
  act_add(feet, 500, 1);
  return 1;
}

static void cute_pose(float dx, float dy, float dz, float roll, float pitch, float yaw, uint16_t ms)
{
  body_pose_t bp = { dx, dy, dz, roll, pitch, yaw };
  vec3_t feet[LEG_COUNT];
  body_feet(&bp, act_height_mm, feet);
  act_add(feet, ms, 1);
}

/* Lean the body away from the front-right leg so the other three carry the
 * weight, then raise that leg and swing it at the hip. */
static void cute_wave(float dx, float dy, float dz, float pitch)
{
  body_pose_t bp = { dx, dy, dz, 0, pitch, 0 };
  vec3_t feet[LEG_COUNT];
  body_feet(&bp, act_height_mm, feet);
  act_add(feet, 500, 1);
  vec3_t down = feet[LEG_FR];
  const float ja[JOINT_COUNT] = { 25.0f, 38.0f, 55.0f }, jb[JOINT_COUNT] = { -5.0f, 38.0f, 55.0f };
  vec3_t a = leg_fk(LEG_FR, ja), b = leg_fk(LEG_FR, jb);
  feet[LEG_FR] = a;  act_add(feet, 350, 1);
  for (uint8_t i = 0; i < 3; i++)
  {
    feet[LEG_FR] = b;  act_add(feet, 220, 1);
    feet[LEG_FR] = a;  act_add(feet, 220, 1);
  }
  feet[LEG_FR] = down;  act_add(feet, 400, 1);
}

static void cute_run(uint8_t n, uint16_t cycles)
{
  static const uint8_t def_cycles[CUTE_COUNT] = { 1, 1, 1, 4, 6, 1, 1, 4, 6, 1 };
  if (cycles == 0) cycles = def_cycles[n];
  act_begin(cute_name[n], 1);
  switch (n)
  {
    case 0: cute_wave(-15.0f, 18.0f, 0.0f, 0.0f); break;
    case 1: cute_wave(-8.0f, 18.0f, -5.0f, -12.0f); break;
    case 2:   /* bow: nose down, two nods */
      cute_pose(0, 0, -4, 0, 14, 0, 600);  cute_pose(0, 0, -4, 0, 14, 0, 500);
      cute_pose(0, 0, -4, 0,  9, 0, 200);  cute_pose(0, 0, -4, 0, 14, 0, 200);
      cute_pose(0, 0, -4, 0,  9, 0, 200);  cute_pose(0, 0, -4, 0, 14, 0, 200);
      cute_pose(0, 0, -4, 0, 14, 0, 300);
      break;
    case 3:   /* push-ups */
      cute_pose(0, 0, -18, 0, 0, 0, 450);  cute_pose(0, 0, -18, 0, 0, 0, 150);
      cute_pose(0, 0,   8, 0, 0, 0, 350);  cute_pose(0, 0,   8, 0, 0, 0, 120);
      break;
    case 4:   /* wiggle: nose a little down, tail end swinging */
      cute_pose(0, 0, -3, 0, 8,  12, 170);  cute_pose(0, 0, -3, 0, 8, -12, 170);
      break;
    case 5:   /* sit: back end down, hold */
      cute_pose(-6, 0, -6, 0, -14, 0, 700);  cute_pose(-6, 0, -6, 0, -14, 0, 1200);
      break;
    case 6:   /* head tilt: one side, hold, the other side, hold */
      cute_pose(0, 0, 0,  12, 0, 0, 400);  cute_pose(0, 0, 0,  12, 0, 0, 700);
      cute_pose(0, 0, 0, -12, 0, 0, 600);  cute_pose(0, 0, 0, -12, 0, 0, 700);
      break;
    case 7:   /* dance: lean and dip to each side with a bounce between */
      cute_pose(0,  10, -8,  8, 0, 0, 220);  cute_pose(0, 0, 4, 0, 0, 0, 220);
      cute_pose(0, -10, -8, -8, 0, 0, 220);  cute_pose(0, 0, 4, 0, 0, 0, 220);
      break;
    case 9:   /* sit and stay: the feet are left where they stand (staggered after a walk), and the pose is held */
    {
      body_pose_t bp = { SIT_DX_MM, 0, SIT_DZ_MM, 0, SIT_PITCH_DEG, 0 };
      vec3_t feet[LEG_COUNT];
      body_feet(&bp, act_height_mm, feet);
      if (drive_parked())
      {
        for (uint8_t l = 0; l < LEG_COUNT; l++)
        {
          feet[l].x += drive_off[l][0]; feet[l].y += drive_off[l][1];
          drive_foot(l, 0.0f, &act_pre.feet[l]);
        }
        act_pre.ms = MOVE_TICK_MS;
      }
      act_add(feet, 900, 1);
      act_start();                 /* no cute_next: it ends in the pose; n stands up again */
      return;
    }
    default:  /* tippy taps: weight back, front feet tap in turn */
    {
      body_pose_t bp = { -12.0f, 0, 0, 0, 0, 0 };
      vec3_t feet[LEG_COUNT];
      body_feet(&bp, act_height_mm, feet);
      for (uint8_t l = 0; l < LEG_COUNT; l++) act_pre.feet[l] = feet[l];
      for (uint8_t k = 0; k < 2; k++)
      {
        uint8_t l = (k == 0) ? LEG_FL : LEG_FR;
        feet[l].z += 10.0f;  act_add(feet, 90, 0);
        feet[l].z -= 10.0f;  act_add(feet, 90, 0);
      }
      break;
    }
  }
  cute_left = cycles;
  act_start();
  act_next = cute_next;
}

static void actions_print(void)
{
  uart_puts("actions (w<n> [cycles]):\r\n");
  for (uint8_t i = 0; i < ACT_COUNT; i++) uart_printf("  w%u  %s\r\n", i, action_name[i]);
}

static void poses_print(void)
{
  uart_puts("poses (x<n>):\r\n");
  for (uint8_t i = 0; i < POSE_COUNT; i++)
  {
    uart_printf("  x%u  %-8s  FL{%d,%d,%d} FR{%d,%d,%d} BL{%d,%d,%d} BR{%d,%d,%d}\r\n", i, poses[i].name,
                round_i(poses[i].deg[0][0]), round_i(poses[i].deg[0][1]), round_i(poses[i].deg[0][2]),
                round_i(poses[i].deg[1][0]), round_i(poses[i].deg[1][1]), round_i(poses[i].deg[1][2]),
                round_i(poses[i].deg[2][0]), round_i(poses[i].deg[2][1]), round_i(poses[i].deg[2][2]),
                round_i(poses[i].deg[3][0]), round_i(poses[i].deg[3][1]), round_i(poses[i].deg[3][2]));
  }
}

static void servo_print(uint8_t idx)
{
  if (idx >= SERVO_COUNT) return;
  uint16_t lo, hi;
  servo_limits(idx, &lo, &hi);
  uart_printf("%c[%2u] %-9s %-11s %4u us   [%4u..%4u] n=%4u\r\n",
              (idx == servo_sel) ? '>' : ' ', idx,
              servos[idx].name, servos[idx].pin, servo_us[idx],
              lo, hi, servo_cal[idx].neutral);
}

static void servo_print_all(void)
{
  for (uint8_t i = 0; i < SERVO_COUNT; i++) servo_print(i);
}

/* ---- BNO085 IMU on a software I2C bus, and level mode ------------------------
 * The MCU's only hardware I2C pins (PB6/PB7) carry the Bluetooth module, so the
 * IMU is bit-banged on D12 = PB4 (SCL) and D11 = PB5 (SDA), about 100 kHz, with
 * clock stretching honoured. These functions are built for size (the rest of the
 * file is -O0 and the flash is nearly full).
 *
 * Mounting: breakout upside down under the body, sensor X toward the back of the
 * robot, sensor Y toward its left (so sensor Z points down). */
#define OPT_SMALL     __attribute__((optimize("Os")))
#define IMU_ADDR      0x4A
#define IMU_SCL       GPIO_PIN_7
#define IMU_SDA       GPIO_PIN_8
#define LEVEL_MAX_DEG   25.0f    /* largest body tilt relative to the feet that level mode will command */
#define LEVEL_STEP_DEG   1.5f    /* largest change per 20 ms frame (75 deg/s) */
#define LEVEL_DEADBAND   0.3f    /* deg: ignore smaller errors, keeps the servos quiet */

static float    imu_up[3];               /* world "up" in the body frame (x fwd, y left, z up), unit length */
static uint32_t imu_last = 0;            /* tick of the last orientation report */
static float    level_roll = 0.0f, level_pitch = 0.0f;   /* commanded body tilt relative to the feet plane, deg */
static float    level_gain = 5.0f;       /* 1/s: fraction of the tilt error removed per second */
static uint32_t level_last = 0;
static uint8_t  level_lost = 0;

/* Move any received console characters into rx_q. Called from the main loop and
 * from inside I2C transfers, so nothing typed is lost while the IMU is read. */
OPT_SMALL static void rx_poll(void)
{
  usb_poll();          /* keep the console moving during IMU transfers */
}

OPT_SMALL static void i2c_delay(void)        /* about 4 us */
{
  uint32_t t0 = DWT->CYCCNT, n = SystemCoreClock / 250000U;
  while ((DWT->CYCCNT - t0) < n) { }
}

OPT_SMALL static void i2c_scl_hi(void)       /* release SCL, wait while the sensor holds it low (5 ms at most) */
{
  GPIOG->BSRR = IMU_SCL;
  uint32_t t0 = DWT->CYCCNT, n = SystemCoreClock / 200U;
  while (!(GPIOG->IDR & IMU_SCL) && (DWT->CYCCNT - t0) < n) { }
}

OPT_SMALL static void i2c_start(void)
{
  GPIOG->BSRR = IMU_SDA; i2c_scl_hi(); i2c_delay();
  GPIOG->BRR  = IMU_SDA; i2c_delay();
  GPIOG->BRR  = IMU_SCL; i2c_delay();
}

OPT_SMALL static void i2c_stop(void)
{
  GPIOG->BRR  = IMU_SDA; i2c_delay();
  i2c_scl_hi(); i2c_delay();
  GPIOG->BSRR = IMU_SDA; i2c_delay();
}

OPT_SMALL static uint8_t i2c_wr(uint8_t b)   /* returns 1 if the sensor acknowledged */
{
  for (uint8_t i = 0; i < 8; i++, b <<= 1)
  {
    if (b & 0x80) GPIOG->BSRR = IMU_SDA; else GPIOG->BRR = IMU_SDA;
    i2c_delay(); i2c_scl_hi(); i2c_delay(); GPIOG->BRR = IMU_SCL;
  }
  GPIOG->BSRR = IMU_SDA; i2c_delay(); i2c_scl_hi(); i2c_delay();
  uint8_t ack = (GPIOG->IDR & IMU_SDA) ? 0 : 1;
  GPIOG->BRR = IMU_SCL;
  rx_poll();
  return ack;
}

OPT_SMALL static uint8_t i2c_rd(uint8_t ack)
{
  uint8_t b = 0;
  GPIOG->BSRR = IMU_SDA;
  for (uint8_t i = 0; i < 8; i++)
  {
    i2c_delay(); i2c_scl_hi(); i2c_delay();
    b = (uint8_t)((b << 1) | ((GPIOG->IDR & IMU_SDA) ? 1 : 0));
    GPIOG->BRR = IMU_SCL;
  }
  if (ack) GPIOG->BRR = IMU_SDA;
  i2c_delay(); i2c_scl_hi(); i2c_delay(); GPIOG->BRR = IMU_SCL;
  GPIOG->BSRR = IMU_SDA;
  rx_poll();
  return b;
}

/* Read one packet from the sensor. Returns the number of payload bytes stored
 * in buf (the rest of a longer packet is read and dropped), 0 if the sensor
 * had nothing to send, -1 if it did not answer. */
OPT_SMALL static int imu_read(uint8_t *buf, uint16_t max, uint8_t *chan)
{
  i2c_start();
  if (!i2c_wr((IMU_ADDR << 1) | 1)) { i2c_stop(); return -1; }
  uint16_t len = i2c_rd(1);
  len |= (uint16_t)(i2c_rd(1) & 0x7F) << 8;
  *chan = i2c_rd(1);
  uint8_t more = (len > 4 && len <= 1024);
  i2c_rd(more);                               /* sequence number */
  uint16_t n = 0;
  if (more)
  {
    len -= 4;
    for (uint16_t i = 0; i < len; i++)
    {
      uint8_t b = i2c_rd((uint8_t)(i + 1 < len));
      if (n < max) buf[n++] = b;
    }
  }
  i2c_stop();
  return n;
}

/* Ask for the game rotation vector (gyro + accelerometer fusion, no compass) every 10 ms. */
OPT_SMALL static uint8_t imu_enable(void)
{
  static uint8_t seq = 0;
  uint8_t p[21] = { 21, 0, 2, 0, 0xFD, 0x08, 0, 0, 0, 0x10, 0x27, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
  p[3] = seq++;
  i2c_start();
  uint8_t ok = i2c_wr(IMU_ADDR << 1);
  for (uint8_t i = 0; i < sizeof p && ok; i++) ok = i2c_wr(p[i]);
  i2c_stop();
  return ok;
}

/* Read whatever the sensor has queued. Returns 1 if imu_up was updated. */
OPT_SMALL static uint8_t imu_poll(void)
{
  uint8_t buf[48], ch, got = 0;
  for (uint8_t k = 0; k < 4; k++)
  {
    int n = imu_read(buf, sizeof buf, &ch);
    if (n <= 0) break;
    if (ch != 3) continue;                    /* only the sensor-report channel matters */
    int i = 0;
    while (i < n)
    {
      uint8_t id = buf[i];
      if (id == 0xFB || id == 0xFA) { i += 5; continue; }     /* timestamps */
      if (id != 0x08 || i + 12 > n) break;
      const float q14 = 1.0f / 16384.0f;
      float x = (float)(int16_t)(buf[i + 4]  | (buf[i + 5]  << 8)) * q14;
      float y = (float)(int16_t)(buf[i + 6]  | (buf[i + 7]  << 8)) * q14;
      float z = (float)(int16_t)(buf[i + 8]  | (buf[i + 9]  << 8)) * q14;
      float w = (float)(int16_t)(buf[i + 10] | (buf[i + 11] << 8)) * q14;
      /* world up as the sensor sees it = third row of the rotation matrix,
       * then sensor axes -> body axes for the mounting described above */
      imu_up[0] = -2.0f * (x * z - w * y);
      imu_up[1] =  2.0f * (y * z + w * x);
      imu_up[2] = -(1.0f - 2.0f * (x * x + y * y));
      imu_last  = HAL_GetTick();
      got = 1;
      i += 12;
    }
  }
  return got;
}

/* Set up the pins and the sensor. Returns 1 once an orientation has arrived. */
OPT_SMALL static uint8_t imu_init(void)
{
  GPIO_InitTypeDef g = { 0 };
  uint8_t buf[4], ch;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     /* cycle counter, for the bit timing */
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
  __HAL_RCC_GPIOG_CLK_ENABLE();
  GPIOG->BSRR = IMU_SCL | IMU_SDA;
  g.Pin = IMU_SCL | IMU_SDA; g.Mode = GPIO_MODE_OUTPUT_OD; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &g);
  for (uint8_t i = 0; i < 9; i++) { GPIOG->BRR = IMU_SCL; i2c_delay(); i2c_scl_hi(); i2c_delay(); }   /* free a stuck bus */
  i2c_stop();
  for (uint8_t k = 0; k < 8; k++) if (imu_read(buf, sizeof buf, &ch) <= 0) break;   /* drop the boot messages */
  if (!imu_enable()) return 0;
  uint32_t t0 = HAL_GetTick();
  while (HAL_GetTick() - t0 < 1000U)
  {
    if (imu_poll()) return 1;
    HAL_Delay(5);
  }
  return 0;
}

/* Body tilt in degrees, same sign convention as body_pose_t:
 * roll + = left side up, pitch + = nose down. */
OPT_SMALL static void imu_angles(float *roll, float *pitch)
{
  *roll  = atan2f(imu_up[1], imu_up[2]) * RAD2DEG;
  *pitch = atan2f(-imu_up[0], sqrtf(imu_up[1] * imu_up[1] + imu_up[2] * imu_up[2])) * RAD2DEG;
}

/* Pose the body at (roll, pitch) relative to the feet plane, feet where they
 * are. Returns 0 and changes nothing if a leg cannot reach or a joint limit is hit. */
OPT_SMALL static uint8_t level_try(float roll, float pitch)
{
  body_pose_t bp = { 0, 0, 0, 0, 0, 0 };
  vec3_t feet[LEG_COUNT];
  float  deg[LEG_COUNT][JOINT_COUNT];
  bp.roll = roll; bp.pitch = pitch;
  body_feet(&bp, act_height_mm, feet);
  for (uint8_t l = 0; l < LEG_COUNT; l++)
  {
    if (leg_ik(l, feet[l], deg[l])) return 0;
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
    {
      float mn, mx;
      joint_limits_deg(l, j, &mn, &mx);
      if (deg[l][j] < mn || deg[l][j] > mx) return 0;
    }
  }
  for (uint8_t l = 0; l < LEG_COUNT; l++)
    for (uint8_t j = 0; j < JOINT_COUNT; j++) joint_set_deg(l, j, deg[l][j]);
  level_roll = roll; level_pitch = pitch;
  return 1;
}

OPT_SMALL static float level_step(float cmd, float err, float k)
{
  float d = (fabsf(err) < LEVEL_DEADBAND) ? 0.0f : -k * err;
  if (d >  LEVEL_STEP_DEG) d =  LEVEL_STEP_DEG;
  if (d < -LEVEL_STEP_DEG) d = -LEVEL_STEP_DEG;
  cmd += d;
  if (cmd >  LEVEL_MAX_DEG) cmd =  LEVEL_MAX_DEG;
  if (cmd < -LEVEL_MAX_DEG) cmd = -LEVEL_MAX_DEG;
  return cmd;
}

/* One frame of level mode: measure the body's tilt and turn the body against
 * it, a little each frame (integral control), until the tilt reads zero. */
OPT_SMALL static void level_tick(void)
{
  if (level_state == 0) return;
  uint32_t now = HAL_GetTick();
  if (level_state == 1)
  {
    if (move_active) return;                  /* still walking to the stance */
    level_state = 2; level_roll = 0.0f; level_pitch = 0.0f; level_lost = 0;
    imu_last = now; level_last = now;
  }
  if ((now - level_last) < MOVE_TICK_MS) return;
  level_last = now;
  if (!imu_poll())
  {
    if ((now - imu_last) > 500U)              /* sensor silent (reset by a supply dip?): ask again, hold the pose */
    {
      if (!level_lost) { level_lost = 1; uart_puts("level: IMU not answering, holding pose\r\n"); }
      imu_enable();
      imu_last = now;
    }
    return;
  }
  level_lost = 0;
  float roll, pitch;
  imu_angles(&roll, &pitch);
  float k  = level_gain * ((float)MOVE_TICK_MS / 1000.0f);
  float nr = level_step(level_roll,  roll,  k);
  float np = level_step(level_pitch, pitch, k);
  if (!level_try(nr, np))                     /* out of reach: move whichever axis still can */
    if (!level_try(nr, level_pitch)) level_try(level_roll, np);
}

OPT_SMALL static void level_cmd(const char *line, int32_t arg)
{
  if (line[1] != '\0' && arg == 0) { motion_stop(); uart_puts("level off\r\n"); return; }
  if (arg >= 1 && arg <= 20) level_gain = (float)arg;
  motion_stop();
  if (!imu_init()) { uart_puts("IMU not answering (BNO085 on Qwiic J7)\r\n"); return; }
  if (imu_up[2] < 0.5f) { uart_puts("IMU reads the body more than 60 deg from upright: not starting\r\n"); return; }
  vec3_t tgt[LEG_COUNT];
  for (uint8_t l = 0; l < LEG_COUNT; l++) { tgt[l].x = stance_out_mm; tgt[l].y = stance_fwd[l]; tgt[l].z = -act_height_mm; }
  robot_move_feet(tgt);
  level_state = 1;
  uart_printf("level mode on, gain %d (L<1..20>); z or L0 stops\r\n", round_i(level_gain));
}

OPT_SMALL static void imu_cmd(void)
{
  float roll, pitch;
  if (level_state != 2 && !imu_init()) { uart_puts("IMU not answering (BNO085 on Qwiic J7)\r\n"); return; }
  imu_angles(&roll, &pitch);
  uart_printf("body roll %d pitch %d deg (+ = left side up / nose down)   level command %d %d\r\n",
              round_i(roll), round_i(pitch), round_i(level_roll), round_i(level_pitch));
}

static void cmd_help(void)
{
  uart_puts("\r\nServo: s<n> select   + - / > < step 10 / 50 us   p<us> pulse   a<us> all   l list\r\n"
            "Joint: j<L><J><deg>  L 0 FL,1 FR,2 BL,3 BR  J h k f  e.g. j1k-20   J<J><deg> all legs   g list\r\n"
            "Pose:  x list   x<n> go   n stand (stance)   c calibration neutral   t<ms> move time\r\n"
            "IK (leg frame mm: x out, y fwd, z up): f<L> x y z   F x y z all   h<mm> [out] height   k print feet\r\n"
            "Walk:  w list   w<n> [cycles]   d demo   z stop   q list cute moves   q<n> [cycles]\r\n"
            "       D drive mode (keys)   W <mm> [deg] path   y<deg> turn   Y<pct> ground gain (100)\r\n"
            "       v<ms> creep phase (300)   V<ms> trot phase (250)   U<mm> trot lift (18)   P<mm> trot press (5)   i <ext> [crouch] [hold] hop shape\r\n"
            "       r<mm> stride (40)   u<mm> lift (40)   e[mm] X stance (40) / auto   b<mm> lean fwd (0)   o<L> lift test   S<mm> balance margin (18)   C<x> <y> weight offset   G show all walk settings\r\n"
            "       K1 [cycle ms] [margin mm] [lift mm] continuous walk for forward/back (K0 = stepping walk, K = show)\r\n"
            "       B <height> [hold ms] press: body down with the feet where they stand, hold, back up\r\n"
            "       T <fwd %> <turn %> steer the walk (camera tracking): repeat every second or it stops; T 0 0 stops\r\n"
            "       m<deg> hip swing toward body middle (40): widen to probe the mechanical limit\r\n"
            "Level: L [gain 1..20] hold the body level from the IMU (z or L0 stops)   I print IMU tilt\r\n"
            "Lines end with Enter; + - < > act at once.   ? help\r\n\r\n");
}

/* Execute one complete command line (already stripped of CR/LF). */
static void cmd_execute(const char *line)
{
  if (line[0] == '\0') return;
  char    op  = line[0];
  int32_t arg = (line[1] != '\0') ? (int32_t)strtol(&line[1], NULL, 10) : -1;

  switch (op)
  {
    case 's':
      if (arg >= 0 && arg < SERVO_COUNT) { servo_sel = (uint8_t)arg; servo_print(servo_sel); }
      else uart_puts("bad servo index (0-11)\r\n");
      break;
    case 'p':
      motion_stop();
      if (arg >= 0) { servo_set(servo_sel, arg); servo_print(servo_sel); }
      else uart_puts("usage: p<us>\r\n");
      break;
    case 'a':
      motion_stop();
      if (arg >= 0) { for (uint8_t i = 0; i < SERVO_COUNT; i++) servo_set(i, arg); servo_print_all(); }
      else uart_puts("usage: a<us>\r\n");
      break;
    case 'n':   /* n: stand at the walking stance (height, out, lean, centred hips) */
    {
      if (!act_active && drive_parked())
      {
        /* staggered after a walk: step each foot home instead of sliding all four */
        drive_cmd_sx = drive_cmd_sy = drive_cmd_sth = 0.0f;
        drive_homing = 1;
        drive_start(0.0f);
        uart_puts("squaring up: stepping each foot back to the stance\r\n");
        break;
      }
      vec3_t tgt[LEG_COUNT];
      for (uint8_t l = 0; l < LEG_COUNT; l++) { tgt[l].x = stance_out_mm; tgt[l].y = stance_fwd[l]; tgt[l].z = -act_height_mm; }
      robot_move_feet(tgt);
      uart_printf("standing: height %d mm, feet %d out, lean %d mm fwd (c or x0 = calibration pose)\r\n",
                  round_i(act_height_mm), round_i(stance_out_mm), round_i(body_lean_mm));
      break;
    }
    case 'c':   /* c: every joint at angle 0, the calibration pose (same as x0) */
      robot_move_pose(&poses[0]);
      uart_printf("moving to calibration neutral over %lu ms\r\n", (unsigned long)move_duration);
      break;
    case 'x':
      if (arg < 0) { poses_print(); break; }
      if ((uint32_t)arg >= POSE_COUNT) { uart_puts("bad pose index (x lists them)\r\n"); break; }
      robot_move_pose(&poses[arg]);
      uart_printf("moving to '%s' over %lu ms\r\n", poses[arg].name, (unsigned long)move_duration);
      break;
    case 't':
      if (arg > 0 && arg <= 20000) { move_duration = (uint32_t)arg; uart_printf("move duration %ld ms\r\n", (long)arg); }
      else uart_puts("usage: t<ms>  (1..20000)\r\n");
      break;
    case 'g':
      joints_print();
      break;
    case 'k':
      feet_print();
      break;
    case 'i':   /* i <extend> [crouch] [hold_ms]: hop shape */
    {
      const char *s = &line[1];
      char *end;
      long ext = strtol(s, &end, 10);
      if (end == s || ext < 0 || ext > 30) { uart_puts("usage: i <extend> [crouch] [hold_ms]   extend 0..30, crouch 0..30 mm, hold 50..400 ms\r\n"); break; }
      s = end;
      long cr = strtol(s, &end, 10);
      if (end != s) { if (cr < 0 || cr > 30) { uart_puts("crouch must be 0..30 mm\r\n"); break; } hop_crouch_mm = (float)cr; s = end; }
      long hold = strtol(s, &end, 10);
      if (end != s) { if (hold < 50 || hold > 400) { uart_puts("hold must be 50..400 ms\r\n"); break; } hop_hold_ms = (uint32_t)hold; }
      hop_extend_mm = (float)ext;
      uart_printf("hop: extend %d above standing, crouch %d below, hold %lu ms\r\n",
                  round_i(hop_extend_mm), round_i(hop_crouch_mm), (unsigned long)hop_hold_ms);
      break;
    }
    case 'V':   /* V<ms>: trot phase time (one diagonal pair's step); smaller = faster */
      if (arg >= 60 && arg <= 2000) { trot_phase_ms = (uint32_t)arg; uart_printf("trot phase %ld ms (cycle %ld ms)\r\n", (long)arg, (long)arg * 2); }
      else uart_puts("usage: V<ms>  (60..2000)\r\n");
      break;
    case 'U':   /* U<mm>: trot lift */
      if (line[1] != '\0' && arg >= 5 && arg <= 30) trot_lift_mm = (float)arg;
      uart_printf("trot lift %d mm (U<mm>, 5..30)\r\n", round_i(trot_lift_mm));
      break;
    case 'P':   /* P<mm>: trot press, how far the supporting pair pushes down */
      if (line[1] != '\0' && arg >= 0 && arg <= 15) trot_press_mm = (float)arg;
      uart_printf("trot press %d mm (P<mm>, 0..15)\r\n", round_i(trot_press_mm));
      break;
    case 'v':   /* v<ms>: gait phase time (one leg step); smaller = faster */
      if (arg >= 100 && arg <= 5000) { gait_phase_ms = (uint32_t)arg; uart_printf("gait phase %ld ms (fast walks use %ld)\r\n", (long)arg, (long)arg / 2); }
      else uart_puts("usage: v<ms>  (100..5000)\r\n");
      break;
    case 'e':   /* e<mm>: X stance spread (front feet +mm, back feet -mm); e alone = auto-centre */
      if (line[1] == '\0') { stance_auto(); uart_puts("stance auto-centred on hip ranges\r\n"); stance_print(); }
      else if (arg >= -40 && arg <= 40) { stance_set((float)arg); stance_print(); }
      else uart_puts("usage: e<mm>  (-40..40), e alone resets to auto\r\n");
      break;
    case 'm':   /* m<deg>: hip swing toward the body middle (front hips back, back hips fwd); m alone prints */
      if (line[1] == '\0') { uart_printf("hip swing toward middle %d deg (toward own end %d)\r\n", round_i(hip_mid_deg), round_i(HIP_SWING_END_DEG)); break; }
      if (arg < 5 || arg > 45) { uart_puts("usage: m<deg>  (5..45, default 40) hip swing toward the body middle\r\n"); break; }
      hip_mid_deg = (float)arg;
      stance_apply();     /* the auto stance re-centres on the new range */
      uart_printf("hip swing toward middle %ld deg. Probe: s10 then - (FL back), s1 then + (FR back), s5 then + (BL fwd), s7 then - (BR fwd)\r\n", (long)arg);
      stance_print();
      break;
    case 'b':   /* b<mm>: body lean forward (feet this far behind nominal); b alone prints */
      if (line[1] == '\0') { uart_printf("body lean %d mm fwd\r\n", round_i(body_lean_mm)); break; }
      if (arg < -20 || arg > 30) { uart_puts("usage: b<mm>  (-20..30, default 10) body lean forward\r\n"); break; }
      body_lean_mm = (float)arg;
      stance_apply();
      {
        vec3_t tgt[LEG_COUNT];
        for (uint8_t l = 0; l < LEG_COUNT; l++) { tgt[l].x = stance_out_mm; tgt[l].y = stance_fwd[l]; tgt[l].z = -act_height_mm; }
        robot_move_feet(tgt);
      }
      stance_print();
      break;
    case 'o':   /* o<L>: static lift test of one leg */
      if (line[1] < '0' || line[1] > '3') { uart_puts("usage: o<L>   L=0 FL,1 FR,2 BL,3 BR\r\n"); break; }
      lift_test((uint8_t)(line[1] - '0'));
      break;
    case 'u':   /* u<mm>: swing-leg lift */
      if (arg >= 5 && arg <= 45) { gait_lift_mm = (float)arg; uart_printf("lift %ld mm (%d available at this stance)\r\n", (long)arg, round_i(gait_lift_allowed())); }
      else uart_puts("usage: u<mm>  (5..45)\r\n");
      break;
    case 'r':   /* r<mm>: stride length per step */
      if (arg >= 5 && arg <= 80) { gait_step_mm = (float)arg; uart_printf("stride %ld mm\r\n", (long)arg); }
      else uart_puts("usage: r<mm>  (5..80)\r\n");
      break;
    case 'd':   /* demo: all body actions and both walks, back to back */
      motion_stop();
      demo_idx    = 0;
      demo_active = 1;
      uart_printf("demo: %u actions x %u cycles each, z stops\r\n", (unsigned)DEMO_COUNT, DEMO_CYCLES);
      break;
    case 'z':
      motion_stop();
      uart_puts("stopped, holding position\r\n");
      break;
    case 'w':   /* w<n> [cycles] */
    {
      if (arg < 0) { actions_print(); break; }
      if (arg >= (int32_t)ACT_COUNT) { uart_puts("bad action (w lists them)\r\n"); break; }
      const char *s = &line[1];
      char *end;
      strtol(s, &end, 10);                       /* skip the action number */
      long cycles = strtol(end, &end, 10);       /* optional */
      if (cycles <= 0)
      {
        if      (arg == ACT_HOP)                                       cycles = 1;
        else if (arg == ACT_TROT_FWD      || arg == ACT_TROT_BACK)      cycles = TROT_DEFAULT_CYCLES;
        else if (arg == ACT_WALK_FWD_LONG || arg == ACT_WALK_BACK_LONG) cycles = WALK_LONG_DEFAULT_CYCLES;
        else if (arg >= ACT_WALK_FWD      && arg <= ACT_WALK_BACK_FAST) cycles = WALK_DEFAULT_CYCLES;
        else                                                            cycles = 3;
      }
      if (cycles > 1000) cycles = 1000;
      action_run((action_t)arg, (uint16_t)cycles);
      break;
    }
    case 'D':   /* drive mode: single-key piloting until Enter/Esc */
      drive_mode = 1;
      drive_cmd_sx = drive_cmd_sy = drive_cmd_sth = 0.0f;
      drive_help();
      break;
    case 'W':   /* W <mm> [deg]: walk a distance while turning, open loop */
    {
      const char *s = &line[1];
      char *end;
      long dist = strtol(s, &end, 10);
      if (end == s || dist < -5000 || dist > 5000) { uart_puts("usage: W <mm> [deg]   mm forward (neg = back), deg left (neg = right)\r\n"); break; }
      s = end;
      long deg = strtol(s, &end, 10);
      if (end == s) deg = 0;
      if (deg < -3600 || deg > 3600) { uart_puts("deg must be -3600..3600\r\n"); break; }
      if (dist == 0 && deg == 0) { uart_puts("nothing to do\r\n"); break; }
      drive_path((float)dist, (float)deg);
      break;
    }
    case 'Y':   /* Y<pct>: ground gain for W and y, measured / commanded */
      if (arg == -1 && line[1] == '\0') { uart_printf("gain %u%%   Y<pct> sets it: 100 x measured / commanded, 20..150\r\n", drive_eff_pct); break; }
      if (arg < 20 || arg > 150) { uart_puts("pct must be 20..150\r\n"); break; }
      drive_eff_pct = (uint8_t)arg; uart_printf("gain %u%%\r\n", drive_eff_pct);
      break;
    case 'y':   /* y<deg>: turn in place */
      if (arg == -1 && line[1] == '\0') { uart_puts("usage: y<deg>   turn in place, + left, - right, e.g. y90\r\n"); break; }
      if (arg < -3600 || arg > 3600 || arg == 0) { uart_puts("deg must be -3600..3600, not 0\r\n"); break; }
      drive_path(0.0f, (float)arg);
      break;
    case 'h':   /* h <height> [out]: stand at body height mm (and feet out mm); the walk uses them too */
    {
      const char *s = &line[1];
      char *end;
      long hgt = strtol(s, &end, 10);
      if (end == s || hgt < 5 || hgt > 70) { uart_puts("usage: h <height> [out]   height 5..70 mm, out 30..85 mm\r\n"); break; }
      s = end;
      long out = strtol(s, &end, 10);
      if (end != s)
      {
        if (out < 30 || out > 85) { uart_puts("out must be 30..85 mm\r\n"); break; }
        stance_out_mm = (float)out;
        stance_apply();     /* auto stance keeps each hip at the same angle; e<mm> spread and lean stay in mm */
      }
      act_height_mm = (float)hgt;
      vec3_t tgt[LEG_COUNT];
      for (uint8_t l = 0; l < LEG_COUNT; l++) { tgt[l].x = stance_out_mm; tgt[l].y = stance_fwd[l]; tgt[l].z = -act_height_mm; }
      robot_move_feet(tgt);
      uart_printf("height %d mm, feet %d mm out; walks and actions use this. lift available: %d mm\r\n",
                  round_i(act_height_mm), round_i(stance_out_mm), round_i(gait_lift_allowed()));
      break;
    }
    case 'f':   /* f<L> x y z : one foot */
    case 'F':   /* F x y z    : all feet */
    {
      const char *s = &line[1];
      int leg = -1;
      if (op == 'f')
      {
        if (*s < '0' || *s > '3') { uart_puts("usage: f<L> x y z   L=0..3\r\n"); break; }
        leg = *s++ - '0';
      }
      long v[3];
      char *end;
      int ok = 1;
      for (int i = 0; i < 3; i++)
      {
        v[i] = strtol(s, &end, 10);
        if (end == s) { ok = 0; break; }
        s = end;
      }
      if (!ok) { uart_puts("need three numbers: x y z (mm)\r\n"); break; }
      vec3_t tgt[LEG_COUNT];
      for (uint8_t l = 0; l < LEG_COUNT; l++)
      {
        if (leg < 0 || l == (uint8_t)leg) { tgt[l].x = (float)v[0]; tgt[l].y = (float)v[1]; tgt[l].z = (float)v[2]; }
        else tgt[l] = leg_foot_pos(l);     /* other legs stay where they are */
      }
      robot_move_feet(tgt);
      break;
    }
    case 'j':   /* j<L><J><deg>  one joint */
    case 'J':   /* J<J><deg>     same joint on all legs */
    {
      const char *s = &line[1];
      int leg = -1;
      if (op == 'j')
      {
        if (*s < '0' || *s > '3') { uart_puts("usage: j<L><J><deg>  L=0..3\r\n"); break; }
        leg = *s++ - '0';
      }
      int joint = -1;
      for (uint8_t k = 0; k < JOINT_COUNT; k++) if (*s == joint_key[k]) joint = k;
      if (joint < 0) { uart_puts("joint must be h, k or f\r\n"); break; }
      s++;
      char *end;
      long d = strtol(s, &end, 10);
      if (end == s) { uart_puts("missing angle\r\n"); break; }
      motion_stop();     /* a direct joint command cancels any running move */
      if (leg >= 0) joint_set_deg((uint8_t)leg, (uint8_t)joint, (float)d);
      else for (uint8_t l = 0; l < LEG_COUNT; l++) joint_set_deg(l, (uint8_t)joint, (float)d);
      joints_print();
      break;
    }
    case 'C':   /* C<x> <y>: centre of mass offset from the body centre, mm (x forward, y left); C alone prints */
    {
      char *end; const char *sp = &line[1];
      long cx = strtol(sp, &end, 10);
      if (end != sp) { long cy = strtol(end, NULL, 10); if (cx >= -30 && cx <= 30 && cy >= -30 && cy <= 30) { com_x_mm = (float)cx; com_y_mm = (float)cy; } }
      uart_printf("centre of mass assumed %d mm forward, %d mm left of the body centre (C<x> <y>, -30..30)\r\n", round_i(com_x_mm), round_i(com_y_mm));
      break;
    }
    case 'T':   /* T <fwd %> <turn %>: steer the walk, for camera tracking. Repeat at least once a second; T 0 0 stops */
    {
      const char *s = &line[1];
      char *end;
      long fwd = strtol(s, &end, 10);
      if (end == s) { uart_puts("usage: T <fwd %> <turn %>   -100..100 each, turn + = left; T 0 0 stops; walking stops by itself 1.5 s after the last T\r\n"); break; }
      s = end;
      long turn = strtol(s, &end, 10);
      if (end == s) turn = 0;
      if (fwd  >  100) fwd  =  100;
      if (fwd  < -100) fwd  = -100;
      if (turn >  100) turn =  100;
      if (turn < -100) turn = -100;
      float D  = gait_step_mm;
      float Tt = D / drive_max_swing(0.0f, 0.0f, 1.0f);       /* deg per swing unit that uses the whole stride */
      float sx = D * (float)fwd / 100.0f, sth = Tt * (float)turn / 100.0f;
      int walking = act_active && act_next == drive_next;
      if (fwd == 0 && turn == 0)
      {
        track_on = 0;
        if (walking) { track_pend_sx = track_pend_sth = 0.0f; track_pend = 1; }   /* finish the cycle, then stop */
        else uart_puts("action 'drive' done\r\n");               /* already standing: answer as a finished walk does */
        break;
      }
      float m = drive_max_swing(sx, 0.0f, sth);
      if (m > D) { float k = D / m; sx *= k; sth *= k; }
      track_on = 1; track_tick = HAL_GetTick();
      if (walking) { track_pend_sx = sx; track_pend_sth = sth; track_pend = 1; }   /* taken up when the next cycle starts */
      else
      {
        drive_div = 1; track_pend = 0;
        drive_cmd_sx = sx; drive_cmd_sy = 0.0f; drive_cmd_sth = sth;
        uart_printf("track: walking, steered by T (fwd %ld%%, turn %ld%%), new commands taken at each cycle start\r\n", fwd, turn);
        drive_start(0.0f);
      }
      break;
    }
    case 'B':   /* B <height> [hold ms]: press the body down to height mm, feet where they stand, then back up */
    {
      const char *s = &line[1];
      char *end;
      long low = strtol(s, &end, 10);
      if (end == s || low < 5 || low > 70) { uart_puts("usage: B <height> [hold ms]   height 5..70 mm, hold 0..10000 ms (default 1000)\r\n"); break; }
      s = end;
      long hold = strtol(s, &end, 10);
      if (end == s) hold = 1000;
      if (hold < 0) hold = 0;
      if (hold > 10000) hold = 10000;
      uart_printf("press: body down to %ld mm, hold %ld ms, back up\r\n", low, hold);
      press_run((float)low, (uint32_t)hold);
      break;
    }
    case 'Q':   /* Q dx dy dz [roll pitch yaw]: move the body to this pose over the planted feet and hold it (mm, deg); n stands again */
    {
      const char *s = &line[1];
      char *end;
      long v[6] = { 0, 0, 0, 0, 0, 0 };
      int got = 0;
      for (int i = 0; i < 6; i++) { v[i] = strtol(s, &end, 10); if (end == s) { v[i] = 0; break; } s = end; got++; }
      if (got < 3 || labs(v[0]) > 40 || labs(v[1]) > 40 || labs(v[2]) > 40 || labs(v[3]) > 25 || labs(v[4]) > 25 || labs(v[5]) > 25)
      { uart_puts("usage: Q dx dy dz [roll pitch yaw]   body forward, left, up in mm (each within 40), then deg (each within 25; pitch + = nose down)\r\n"); break; }
      body_pose_t bp = { (float)v[0], (float)v[1], (float)v[2], (float)v[3], (float)v[4], (float)v[5] };
      vec3_t feet[LEG_COUNT];
      body_feet(&bp, act_height_mm, feet);
      robot_move_feet(feet);
      uart_printf("body pose: %ld fwd, %ld left, %ld up mm; roll %ld, pitch %ld, yaw %ld deg; held (n = stand)\r\n", v[0], v[1], v[2], v[3], v[4], v[5]);
      break;
    }
    case 'G':   /* G: every walk setting on two lines, changing nothing */
      uart_printf("h%d %d (height, feet out)   e%s%d (spread)   b%d (lean)   m%d (hip swing to middle)\r\n",
                  round_i(act_height_mm), round_i(stance_out_mm), stance_is_auto ? " auto, was " : "", round_i(stance_spread_mm),
                  round_i(body_lean_mm), round_i(hip_mid_deg));
      uart_printf("r%d (stride)   u%d (lift, %d available)   v%lu (step time ms)   S%d (balance margin)   C%d %d (weight offset)   Y%u (ground gain %%)\r\n",
                  round_i(gait_step_mm), round_i(gait_lift_mm), round_i(gait_lift_allowed()), (unsigned long)gait_phase_ms,
                  round_i(body_shift_mm), round_i(com_x_mm), round_i(com_y_mm), drive_eff_pct);
      uart_printf("K%u %lu %d %d (%s walk; continuous: cycle ms, balance margin, lift)\r\n",
                  glide_sel, (unsigned long)glide_cycle_ms, round_i(glide_margin_mm), round_i(glide_lift_mm), glide_sel ? "continuous" : "stepping");
      break;
    case 'K':   /* K<0|1> [cycle ms] [margin mm] [lift mm]: continuous walk on/off and its settings; K alone prints */
    {
      const char *s = &line[1];
      char *end;
      long v = strtol(s, &end, 10);
      if (end != s)
      {
        if (v != 0 && v != 1) { uart_puts("usage: K0 stepping walk, K1 continuous walk; K1 <cycle ms 300..4000> [margin mm 0..25] [lift mm 5..40]\r\n"); break; }
        if (act_active && act_next == drive_next && (uint8_t)v != glide_sel) { uart_puts("stop the walk first (z or x), then change the kind of walk\r\n"); break; }
        glide_sel = (uint8_t)v; s = end;
        v = strtol(s, &end, 10);
        if (end != s) { if (v < 300 || v > 4000) { uart_puts("cycle must be 300..4000 ms\r\n"); break; } glide_cycle_ms = (uint32_t)v; s = end; }
        v = strtol(s, &end, 10);
        if (end != s) { if (v < 0 || v > 25) { uart_puts("margin must be 0..25 mm\r\n"); break; } glide_margin_mm = (float)v; s = end; }
        v = strtol(s, &end, 10);
        if (end != s) { if (v < 5 || v > 40) { uart_puts("lift must be 5..40 mm\r\n"); break; } glide_lift_mm = (float)v; glide_lift_now = fminf(glide_lift_mm, gait_lift_allowed()); }
      }
      uart_printf("K%u %lu %d %d: %s walk for forward and back; continuous: cycle %lu ms, balance margin %d mm, lift %d mm (%d available); about %d mm/s commanded at r%d\r\n",
                  glide_sel, (unsigned long)glide_cycle_ms, round_i(glide_margin_mm), round_i(glide_lift_mm), glide_sel ? "continuous" : "stepping",
                  (unsigned long)glide_cycle_ms, round_i(glide_margin_mm), round_i(glide_lift_mm), round_i(gait_lift_allowed()),
                  round_i(gait_step_mm * 100.0f / (100.0f - (float)GLIDE_SWING_PCT) * 1000.0f / (float)glide_cycle_ms), round_i(gait_step_mm));
      break;
    }
    case 'S':   /* S<mm>: balance margin kept while a leg is up; S alone prints */
      if (line[1] != '\0' && arg >= 0 && arg <= 40) body_shift_mm = (float)arg;
      uart_printf("balance margin %d mm (S<mm>, 0..40; 0 = off)\r\n", round_i(body_shift_mm));
      break;
    case 'q':   /* q<n> [cycles]: cute moves */
    {
      if (arg < 1 || arg > (int32_t)CUTE_COUNT)
      {
        uart_puts("cute moves (q<n> [cycles]):\r\n");
        for (uint8_t i = 0; i < CUTE_COUNT; i++) uart_printf("  q%u  %s\r\n", i + 1, cute_name[i]);
        break;
      }
      char *end;
      strtol(&line[1], &end, 10);
      long cycles = strtol(end, &end, 10);
      if (cycles < 0 || cycles > 100) cycles = 0;
      cute_run((uint8_t)(arg - 1), (uint16_t)cycles);
      break;
    }
    case 'L':   /* L [gain]: level mode; L0 off */
      level_cmd(line, arg);
      break;
    case 'I':   /* I: print the IMU's roll and pitch */
      imu_cmd();
      break;
    case 'l':
      servo_print_all();
      break;
    case '?':
      cmd_help();
      break;
    default:
      uart_printf("unknown command '%c' (? for help)\r\n", op);
      break;
  }
}

/* Feed one received character. Step keys act immediately when no partial
 * line is pending; everything else is line-buffered until Enter. */
static void cmd_feed_char(char c)
{
  uint32_t now = HAL_GetTick();
  rx_gap  = now - rx_last;
  rx_last = now;
  if (drive_mode) { drive_key(c); return; }
  if (cmd_len == 0)
  {
    int32_t delta = 0;
    switch (c)
    {
      case '+': delta =  SERVO_STEP_SMALL; break;
      case '-': delta = -SERVO_STEP_SMALL; break;
      case '>': delta =  SERVO_STEP_LARGE; break;
      case '<': delta = -SERVO_STEP_LARGE; break;
      default: break;
    }
    if (delta != 0)
    {
      motion_stop();
      servo_set(servo_sel, (int32_t)servo_us[servo_sel] + delta);
      servo_print(servo_sel);
      return;
    }
  }

  if (c == '\r' || c == '\n')
  {
    if (cmd_len > 0)
    {
      uart_puts("\r\n");
      cmd_buf[cmd_len] = '\0';
      cmd_execute(cmd_buf);
      cmd_len = 0;
    }
    return;
  }

  if (c == '\b' || c == 0x7F)
  {
    if (cmd_len > 0) { cmd_len--; uart_puts("\b \b"); }
    return;
  }

  if (c >= ' ' && c < 0x7F && cmd_len < CMD_MAX_LEN)
  {
    cmd_buf[cmd_len++] = c;
    usb_write(&c, 1);   /* echo */
  }
}


/* ---- entry points used by main.c --------------------------------------------- */
/* Pose the robot takes when the servos come on at power-up: index into poses[] (x lists them).
 * 0 = neutral: every servo at 1500 us, hips straight out, femurs level, lower legs vertical.
 * Paul, 2026-12-01: the robot now holds itself up in the neutral pose, so the low "sprawl"
 * (pose 8, the default from 2026-11-30 while the hip brackets folded inward) is no longer needed.
 * The sprawl-walk version of this file is kept as app.c.bak-2026-12-01-sprawl-walk. */
#define POWER_ON_POSE 0
#define WALK_SPREAD_MM 40.0f   /* X stance like pose x3 "spread": a longer support rectangle. Paul 2026-12-11, with the power bank on board (was 0) */

void app_init(void)
{
  robot_neutral();          /* fills servo_us[] with the calibrated neutrals; nothing is driven yet */
  /* Walk set up like the original robot's, which walks well on this board (2026-12-01): neutral
   * stance (40 mm high, feet 60 mm out, straight out from the hips), 600 ms per step, 20 mm lift,
   * 12 mm balance margin. Then tuned on the robot by Paul the same day: crouched and flared stance
   * h30 75, lift u30, stride r60 ("seems good"). Knee limits are still unmeasured. */
  stance_set(WALK_SPREAD_MM);
  for (uint8_t l = 0; l < LEG_COUNT; l++)
    for (uint8_t j = 0; j < JOINT_COUNT; j++)
      joint_set_deg(l, j, poses[POWER_ON_POSE].deg[l][j]);     /* servos are still off: this only sets the targets */
}

const char app_build[] = "reve_mg92b (rev E board, MG92B servos, 40 mm femur; MG92B robot's centres, ranges and walk values, NOT yet checked on this robot)";

void app_char(char c) { cmd_feed_char(c); }
void app_poll(void)   { robot_motion_tick(); }

/* Switch the pulses on, one servo at a time, each at the value the walking code
 * currently holds for it (the neutral pose after power-up). */
void app_servos_on(void)
{
  for (uint8_t i = 0; i < SERVO_COUNT; i++)
  {
    board_servo_write(servos[i].out, servo_us[i]);
    for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 80U; ) usb_poll();
  }
  servo_live = 1;
  uart_puts("servos on\r\n");
}

void app_servos_off(void)
{
  motion_stop();
  servo_live = 0;
  for (uint8_t i = 0; i < SERVO_COUNT; i++) board_servo_write(servos[i].out, 0);
  uart_puts("servos off (limp)\r\n");
}

uint8_t app_servos_live(void) { return servo_live; }
