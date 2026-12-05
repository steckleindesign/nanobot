#!/usr/bin/env python3
"""One-off port: builds src/app_mg90s.c from the Nucleo firmware ../nbfirmware/Core/Src/main.c.
This is the firmware for the ORIGINAL robot (MG90S servos, horn-to-horn legs, 35 mm femur) with
the rev D board in place of the Nucleo and its loose wiring. Geometry, limits, poses, gaits and
the per-servo calibration are exactly the old robot's; only the board layer and the header each
servo plugs into change. Same structure as port_app.py, which made src/app.c for the MG92B build.
After this ran, src/app_mg90s.c is the file to edit; do not re-run it over later edits."""
import re
s = open('../nbfirmware/Core/Src/main.c').read()
def rep(a, b, count=1):
    global s
    assert s.count(a) == count, (a[:70], s.count(a))
    s = s.replace(a, b)
def cut(start, end, new=''):
    global s
    i = s.index(start); j = s.index(end, i)
    s = s[:i] + new + s[j:]

s = s[:s.index('/* USER CODE END 0 */')]                    # drop main() and all CubeMX init code
s = s[s.index('/* Includes ----'):]
s = ('/* nanobot walking code for the ORIGINAL robot (MG90S servos, horn-to-horn legs) on the rev D board.\n'
     ' * Build with make ROBOT=mg90s. The MG92B / printed-bracket robot is src/app.c (ROBOT=mg92b).\n'
     ' * Ported 2026-12-01 from the Nucleo firmware (nbfirmware/Core/Src/main.c) by port_mg90s.py.\n'
     ' * Board specifics live in main.c / usb.c; this file reaches the hardware only through\n'
     ' * board_servo_write(), usb_write(), usb_poll() and the IMU pins PG7/PG8 (Qwiic J7). */\n') + s
rep('#include "main.h"', '#include "board.h"')

# servo table: app servo index n = header number n + 1
cut('typedef struct\n{\n  TIM_HandleTypeDef *tim;', 'typedef struct\n{\n  uint16_t neutral;',
    'typedef struct\n{\n  uint8_t     out;    /* board output number, 0 = header 1 */\n'
    '  const char *name;   /* header on the board */\n  const char *pin;    /* timer channel / MCU pin */\n} servo_t;\n\n'
    '/* Per-servo calibration: the pulse at joint angle 0 and which way the pulse\n'
    ' * runs. The swing either side of 0 is a property of the joint TYPE, not of the\n'
    ' * servo, and lives in the *_SWING_*_DEG defines next to the table. Positive\n'
    ' * joint directions:\n *\n'
    ' *   hip     + forward (toward the robot\'s nose)      - back\n'
    ' *   knee    + bent (crouching)                       - down (standing)\n'
    ' *   foot    + pointed out                            - bent inwards\n */\n')
cut('I2C_HandleTypeDef hi2c1;', '/* USER CODE BEGIN PV */')
cut('static const servo_t servos[SERVO_COUNT] = {', '};\n',
    'static const servo_t servos[SERVO_COUNT] = {\n'
    '  {  0, "header 1",  "TIM3_CH1 PE2"  },   /* 0  */\n  {  1, "header 2",  "TIM3_CH2 PE3"  },   /* 1  */\n'
    '  {  2, "header 3",  "TIM3_CH3 PE4"  },   /* 2  */\n  {  3, "header 4",  "TIM8_CH1 PC6"  },   /* 3  */\n'
    '  {  4, "header 5",  "TIM8_CH2 PC7"  },   /* 4  */\n  {  5, "header 6",  "TIM8_CH3 PC8"  },   /* 5  */\n'
    '  {  6, "header 7",  "TIM1_CH1 PC0"  },   /* 6  */\n  {  7, "header 8",  "TIM1_CH2 PC1"  },   /* 7  */\n'
    '  {  8, "header 9",  "TIM1_CH3 PC2"  },   /* 8  */\n  {  9, "header 10", "TIM4_CH1 PD12" },   /* 9  */\n'
    '  { 10, "header 11", "TIM4_CH2 PD13" },   /* 10 */\n  { 11, "header 12", "TIM4_CH3 PD14" },   /* 11 */\n')

# calibration: each servo keeps the neutral pulse and direction it had on the Nucleo (old servo
# number in the comment); it is only re-indexed to the rev D header it now plugs into.
cut('static const servo_cal_t servo_cal[SERVO_COUNT] = {', '};\n',
    'static const servo_cal_t servo_cal[SERVO_COUNT] = {\n'
    '  { 1500, +1 },   /* S0  header 1   BL hip   (was S5)  */\n  { 1600, +1 },   /* S1  header 2   BL knee  (was S6)  */\n'
    '  { 1800, -1 },   /* S2  header 3   BL foot  (was S0)  */\n  { 1500, +1 },   /* S3  header 4   FL hip   (was S10) */\n'
    '  { 1250, -1 },   /* S4  header 5   FL knee  (was S2)  */\n  { 1180, +1 },   /* S5  header 6   FL foot  (was S8)  */\n'
    '  { 1500, -1 },   /* S6  header 7   BR hip   (was S7)  */\n  { 1400, -1 },   /* S7  header 8   BR knee  (was S11) */\n'
    '  { 1300, +1 },   /* S8  header 9   BR foot  (was S3)  */\n  { 1500, -1 },   /* S9  header 10  FR hip   (was S1)  */\n'
    '  { 1500, +1 },   /* S10 header 11  FR knee  (was S4)  */\n  { 1660, -1 },   /* S11 header 12  FR foot  (was S9)  */\n')
cut('static const uint8_t joint_servo[LEG_COUNT][JOINT_COUNT] = {', '};\n',
    'static const uint8_t joint_servo[LEG_COUNT][JOINT_COUNT] = {\n  /*        hip  knee  foot */\n'
    '  /* FL */ {  3,   4,    5 },\n  /* FR */ {  9,  10,   11 },\n  /* BL */ {  0,   1,    2 },\n  /* BR */ {  6,   7,    8 },\n')
rep('/* Pulse at joint angle 0 and pulse direction, per servo. Recalibrated 2026-11-10. */',
    '/* Pulse at joint angle 0 and pulse direction, per servo: the old robot\'s calibration of 2026-11-10,\n'
    ' * unchanged, re-indexed to the rev D headers. Each leg plugs into its own corner, hip - knee - foot:\n'
    ' * BL 1-2-3, FL 4-5-6, BR 7-8-9, FR 10-11-12. The robot\'s front is the board edge between headers\n'
    ' * 4-6 and 10-12. */')

# console: USB instead of two UARTs
cut('static UART_HandleTypeDef  huart1;', 'static uint16_t servo_us[SERVO_COUNT];')
rep('  HAL_UART_Transmit(con, (const uint8_t *)s, (uint16_t)n, (uint32_t)n * 2 + 20);', '  usb_write(s, (uint32_t)n);')
rep('    HAL_UART_Transmit(con, (const uint8_t *)buf, (uint16_t)n, (uint32_t)n * 2 + 20);', '    usb_write(buf, (uint32_t)n);')
rep('    HAL_UART_Transmit(con, (const uint8_t *)&c, 1, 10);   /* echo */', '    usb_write(&c, 1);   /* echo */')
cut('/* Bluetooth console: HM-10 (BLE to UART) on USART1', '/* Set one servo\'s pulse width')
cut('static uint16_t rx_q[16];', 'static void     rx_poll(void);')
cut('  if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE))', '}\n\nOPT_SMALL static void i2c_delay', '  usb_poll();          /* keep the console moving during IMU transfers */\n')

# servo output: through the board layer, and only while the servos are switched on
rep('  __HAL_TIM_SET_COMPARE(servos[idx].tim, servos[idx].channel, (uint32_t)us);',
    '  if (servo_live) board_servo_write(servos[idx].out, (uint32_t)us);')
rep('static uint16_t servo_us[SERVO_COUNT];', 'static uint8_t  servo_live = 0;               /* 0 = outputs off (limp), 1 = pulses on; ~on / ~off */\nstatic uint16_t servo_us[SERVO_COUNT];')

# IMU: software I2C moves from PB4/PB5 to the Qwiic connector J7, PG7 (SCL) / PG8 (SDA)
s = s.replace('GPIOB->', 'GPIOG->')
rep('#define IMU_SCL       GPIO_PIN_4', '#define IMU_SCL       GPIO_PIN_7')
rep('#define IMU_SDA       GPIO_PIN_5', '#define IMU_SDA       GPIO_PIN_8')
rep('  __HAL_RCC_GPIOB_CLK_ENABLE();\n  GPIOG->BSRR = IMU_SCL | IMU_SDA;', '  __HAL_RCC_GPIOG_CLK_ENABLE();\n  GPIOG->BSRR = IMU_SCL | IMU_SDA;')
rep('  HAL_GPIO_Init(GPIOB, &g);\n  for (uint8_t i = 0; i < 9; i++)', '  HAL_GPIO_Init(GPIOG, &g);\n  for (uint8_t i = 0; i < 9; i++)')
s = s.replace('IMU not answering (BNO085 on D12 = SCL, D11 = SDA)', 'IMU not answering (BNO085 on Qwiic J7)')

s = re.sub(r'^(static void MX_\w+\(void\);|void SystemClock_Config\(void\);)\n', '', s, flags=re.M)   # CubeMX prototypes

s += r'''
/* ---- entry points used by main.c --------------------------------------------- */
void app_init(void)
{
  robot_neutral();          /* fills servo_us[] with the calibrated neutrals; nothing is driven yet */
  stance_auto();
}

const char app_build[] = "mg90s (original robot: MG90S servos, horn legs, 35 mm femur)";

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
'''
open('src/app_mg90s.c', 'w').write(s)
print('app_mg90s.c written,', s.count('\n'), 'lines')
