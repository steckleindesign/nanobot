/* nanobot rev D firmware, board layer: USB console, heartbeat LED, input voltage and
 * current from the INA226, 16 servo PWM outputs (50 Hz, pulse set in microseconds),
 * and a reboot into the USB bootloader. The walking code is app.c; console lines that
 * start with ~ are handled here, everything else is passed to it.
 * Runs on the 16 MHz internal oscillator (no PLL, no crystal). */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board.h"

#define BOOT_MAGIC_ADDR  0x20010000UL       /* just above the linker's RAM region, survives a reset */
#define BOOT_MAGIC       0xB007B007UL
#define INA_ADDR         (0x40 << 1)
#define INA_SHUNT_OHM    0.002f

static I2C_HandleTypeDef hi2c4;

void SysTick_Handler(void) { HAL_IncTick(); }

static void con_printf(const char *fmt, ...)
{
  char b[400];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof b - 1) n = sizeof b - 1;
  if (n > 0) usb_write(b, (uint32_t)n);
}

void board_enter_bootloader(void)
{
  usb_stop();
  HAL_Delay(200);                            /* let the laptop see the unplug */
  *(volatile uint32_t *)BOOT_MAGIC_ADDR = BOOT_MAGIC;
  NVIC_SystemReset();
}

/* Called first thing after reset: if the last run asked for it, jump to ST's ROM bootloader. */
static void bootloader_check(void)
{
  volatile uint32_t *m = (volatile uint32_t *)BOOT_MAGIC_ADDR;
  if (*m != BOOT_MAGIC) return;
  *m = 0;
  /* Make address 0 show the ROM, as it does after a BOOT-button start: the ROM's
   * interrupt vectors are looked up there. Without this its USB interrupts would
   * land in this firmware's handlers. */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  SYSCFG->MEMRMP = (SYSCFG->MEMRMP & ~SYSCFG_MEMRMP_MEM_MODE) | SYSCFG_MEMRMP_MEM_MODE_0;
  SCB->VTOR = 0;
  uint32_t sp = *(uint32_t *)0x1FFF0000UL, pc = *(uint32_t *)0x1FFF0004UL;
  __set_MSP(sp);
  ((void (*)(void))pc)();
}

static void clocks_init(void)
{
  RCC_OscInitTypeDef o = { 0 };
  o.OscillatorType = RCC_OSCILLATORTYPE_HSI48;     /* for USB; the core stays on HSI16 */
  o.HSI48State     = RCC_HSI48_ON;
  o.PLL.PLLState   = RCC_PLL_NONE;
  HAL_RCC_OscConfig(&o);
}

static void gpio_init(void)
{
  GPIO_InitTypeDef g = { 0 };
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  g.Pin = GPIO_PIN_1; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &g);                         /* status LED D30 */
  g.Pin = GPIO_PIN_14 | GPIO_PIN_15; g.Mode = GPIO_MODE_AF_OD; g.Alternate = GPIO_AF4_I2C4;
  HAL_GPIO_Init(GPIOF, &g);                         /* I2C4 to the INA226, pull-ups on the board */
}

static void i2c4_init(void)
{
  __HAL_RCC_I2C4_CLK_ENABLE();
  hi2c4.Instance = I2C4;
  hi2c4.Init.Timing = 0x00303D5B;                   /* 100 kHz from 16 MHz */
  hi2c4.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  HAL_I2C_Init(&hi2c4);
}

/* ---- servo outputs -----------------------------------------------------------
 * Header number -> timer channel, from pdb/README.md. All five timers count
 * microseconds (1 MHz) with a 20 ms period. A pulse of 0 means no pulses: the pin
 * is driven low, and the 74HCT541 buffer holds the servo signal low. */
#define SERVO_COUNT   16
#define SERVO_MIN_US  500
#define SERVO_MAX_US  2500
typedef struct { TIM_TypeDef *tim; uint8_t ch; } servo_out_t;      /* ch 0..3 = CH1..CH4 */
static const servo_out_t servo_out[SERVO_COUNT] = {
  { TIM3, 0 }, { TIM3, 1 }, { TIM3, 2 },      /*  1- 3  corner 1  PE2 PE3 PE4    */
  { TIM8, 0 }, { TIM8, 1 }, { TIM8, 2 },      /*  4- 6  corner 2  PC6 PC7 PC8    */
  { TIM1, 0 }, { TIM1, 1 }, { TIM1, 2 },      /*  7- 9  corner 3  PC0 PC1 PC2    */
  { TIM4, 0 }, { TIM4, 1 }, { TIM4, 2 },      /* 10-12  corner 4  PD12 PD13 PD14 */
  { TIM3, 3 }, { TIM8, 3 }, { TIM1, 3 },      /* 13-15  AUX       PE5 PC9 PC3    */
  { TIM15, 0 },                               /* 16     AUX       PB14           */
};
static uint16_t servo_us[SERVO_COUNT];

void board_servo_write(uint8_t n, uint32_t us)     /* n = 0..15; us = 0 turns the pulses off */
{
  if (n >= SERVO_COUNT) return;
  if (us != 0 && us < SERVO_MIN_US) us = SERVO_MIN_US;
  if (us > SERVO_MAX_US) us = SERVO_MAX_US;
  servo_us[n] = (uint16_t)us;
  (&servo_out[n].tim->CCR1)[servo_out[n].ch] = us;
}

static void pwm_timer_init(TIM_TypeDef *t, uint8_t four_ch, uint8_t has_moe)
{
  const uint32_t pwm1_preload = (6UL << 4) | (1UL << 3);          /* PWM mode 1, compare preload */
  t->PSC   = SystemCoreClock / 1000000UL - 1UL;                   /* 1 us per count */
  t->ARR   = 20000UL - 1UL;                                       /* 20 ms period */
  t->CCMR1 = pwm1_preload | (pwm1_preload << 8);
  if (four_ch) t->CCMR2 = pwm1_preload | (pwm1_preload << 8);
  t->CCR1 = 0; t->CCR2 = 0;
  if (four_ch) { t->CCR3 = 0; t->CCR4 = 0; }
  t->CCER  = four_ch ? 0x1111UL : 0x0011UL;                       /* outputs on, active high */
  if (has_moe) t->BDTR |= TIM_BDTR_MOE;
  t->CR1   = TIM_CR1_ARPE;
  t->EGR   = TIM_EGR_UG;                                          /* load the registers */
  t->CR1  |= TIM_CR1_CEN;
}

static void pwm_pins(GPIO_TypeDef *port, uint32_t pins, uint32_t af)
{
  GPIO_InitTypeDef g = { 0 };
  g.Pin = pins; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW; g.Alternate = af;
  HAL_GPIO_Init(port, &g);
}

static void servo_init(void)
{
  __HAL_RCC_TIM1_CLK_ENABLE(); __HAL_RCC_TIM3_CLK_ENABLE(); __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE(); __HAL_RCC_TIM15_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE(); __HAL_RCC_GPIOE_CLK_ENABLE();
  pwm_timer_init(TIM3, 1, 0); pwm_timer_init(TIM4, 1, 0);
  pwm_timer_init(TIM1, 1, 1); pwm_timer_init(TIM8, 1, 1); pwm_timer_init(TIM15, 0, 1);
  /* timers first (outputs low), then hand the pins over */
  pwm_pins(GPIOE, GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_AF2_TIM3);
  pwm_pins(GPIOC, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9, GPIO_AF4_TIM8);
  pwm_pins(GPIOC, GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3, GPIO_AF2_TIM1);
  pwm_pins(GPIOD, GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14, GPIO_AF2_TIM4);
  pwm_pins(GPIOB, GPIO_PIN_14, GPIO_AF1_TIM15);
}

static void cmd_servos(void)
{
  for (uint8_t i = 0; i < SERVO_COUNT; i++)
    con_printf("%s%2u:%4u%s", (i % 4) ? "   " : "", i + 1, servo_us[i], (i % 4 == 3) ? "\r\n" : "");
}

static int ina_read(uint8_t reg, int16_t *val)
{
  uint8_t b[2];
  if (HAL_I2C_Mem_Read(&hi2c4, INA_ADDR, reg, I2C_MEMADD_SIZE_8BIT, b, 2, 20) != HAL_OK) return -1;
  *val = (int16_t)((b[0] << 8) | b[1]);
  return 0;
}

/* Input current is sampled every 2 ms in the main loop so short peaks (a servo
 * starting or stalling) are not missed; `v` prints the peak and average since the
 * previous `v`. 1 count = 2.5 uV across 2 mOhm = 1.25 mA. */
static int16_t  ina_peak = 0;
static int32_t  ina_sum = 0;
static uint32_t ina_n = 0, ina_last = 0;

/* Low input voltage cutoff (for battery packs and power banks). The input voltage is read
 * every 100 ms and smoothed over about a second; if it stays below lv_mv for 2 s the servos
 * are switched off (the robot goes limp and lies down) and stay off until the input is back
 * above lv_mv + 0.5 V and ~on is sent. Also checked at power-on, so a power bank that cut out
 * and came back does not make the robot stand up by itself on a low input.
 * ~lv shows the setting, ~lv <mV> changes it, ~lv 0 turns it off. Wall supply and a 12 V PD
 * power bank both sit near 12 V; a bank that drops back to 5 V or a flat pack trips it. */
#define LV_DEFAULT_MV   10000
static int32_t  lv_mv = LV_DEFAULT_MV;
static int32_t  lv_filt_mv = -1;           /* smoothed input voltage, -1 = no reading yet */
static uint32_t lv_last = 0, lv_low_since = 0;
static uint8_t  lv_low = 0, lv_tripped = 0;

static int input_mv(void)
{
  int16_t bus;
  if (ina_read(0x02, &bus)) return -1;
  return (int)((uint16_t)bus * 1.25f);       /* 1.25 mV per count */
}

static void lv_poll(void)
{
  uint32_t now = HAL_GetTick();
  if ((now - lv_last) < 100U) return;
  lv_last = now;
  int mv = input_mv();
  if (mv < 0) return;
  lv_filt_mv = (lv_filt_mv < 0) ? mv : (lv_filt_mv * 7 + mv) / 8;   /* about 1 s time constant */
  if (lv_mv <= 0) { lv_low = 0; return; }
  if (lv_filt_mv < lv_mv)
  {
    if (!lv_low) { lv_low = 1; lv_low_since = now; }
    else if (!lv_tripped && (now - lv_low_since) >= 2000U)
    {
      lv_tripped = 1;
      app_servos_off();
      for (uint8_t i = 12; i < SERVO_COUNT; i++) board_servo_write(i, 0);
      con_printf("\r\nLOW INPUT %ld.%02ld V (cutoff %ld.%02ld V): servos off. Recharge or replug, then ~on\r\n",
                 (long)(lv_filt_mv / 1000), (long)((lv_filt_mv % 1000) / 10), (long)(lv_mv / 1000), (long)((lv_mv % 1000) / 10));
    }
  }
  else
  {
    lv_low = 0;
    if (lv_tripped && lv_filt_mv >= lv_mv + 500) lv_tripped = 0;      /* ~on allowed again */
  }
}

static void cmd_lv(const char *arg)
{
  while (*arg == ' ') arg++;
  if (*arg) { long v = strtol(arg, NULL, 10); lv_mv = (v < 0) ? 0 : (int32_t)v; lv_tripped = 0; lv_low = 0; }
  if (lv_mv <= 0) con_printf("low input cutoff off\r\n");
  else con_printf("low input cutoff %ld.%02ld V (servos off after 2 s below it)%s\r\n",
                  (long)(lv_mv / 1000), (long)((lv_mv % 1000) / 10), lv_tripped ? "  TRIPPED: waiting for the input to recover" : "");
}

static void ina_poll(void)
{
  int16_t shunt;
  uint32_t now = HAL_GetTick();
  lv_poll();
  if ((now - ina_last) < 2U) return;
  ina_last = now;
  if (ina_read(0x01, &shunt)) return;
  if (shunt > ina_peak) ina_peak = shunt;
  ina_sum += shunt; ina_n++;
}

static void cmd_power(void)
{
  int16_t shunt, bus, id;
  if (ina_read(0x01, &shunt) || ina_read(0x02, &bus) || ina_read(0xFE, &id))
  { con_printf("INA226 not answering on I2C4\r\n"); return; }
  int mv = (int)((uint16_t)bus * 1.25f);                       /* 1.25 mV per count */
  int ma = (int)((float)shunt * 2.5e-6f / INA_SHUNT_OHM * 1000.0f);   /* 2.5 uV per count */
  int peak = (int)((float)ina_peak * 1.25f), avg = ina_n ? (int)((float)ina_sum / (float)ina_n * 1.25f) : 0;
  con_printf("input %d.%02d V  now %d mA  peak %d mA  average %d mA over %lu samples  (x2.2 = approx 5 V side)\r\n",
             mv / 1000, (mv % 1000) / 10, ma, peak, avg, (unsigned long)ina_n);
  (void)id;
  ina_peak = 0; ina_sum = 0; ina_n = 0;
}

static void cmd_board(const char *line)          /* line without the leading ~ */
{
  if (!strcmp(line, "id")) con_printf("firmware build: %s\r\n", app_build);
  else if (!strcmp(line, "?") || line[0] == '\0')
    con_printf("firmware build: %s\r\n", app_build),
    con_printf("board commands:  ~on  servos on, one at a time   ~off  servos limp   ~v  input volts/amps (peak, average)\r\n"
               "  ~lv  low input cutoff (~lv <mV> sets it, ~lv 0 off; default 10000)\r\n"
               "  ~s  raw output list   ~p<n> <us>  raw pulse on header n (1-16), bypasses the walking code's limits\r\n"
               "  ~t<hz>  stream the thermal camera on the Qwiic socket (use tools/thermal/thermal_stream.py on the laptop), ~t0 stop, ~t status\r\n"
               "  ~x  Dynamixel bus servos on the 4-pin serial header (~x alone for its help; untested)\r\n"
               "  ~link  state of the Pi's serial link on the 4-pin header (opens when the Pi sends the line @nanobot)\r\n"
               "  ~dfu  reboot to the USB bootloader   ~id  which robot this firmware is for.   Everything without ~ goes to the walking code (? for its help)\r\n");
  else if (!strcmp(line, "on"))
  {
    if (lv_tripped) con_printf("input is low (cutoff tripped): not switching on. ~v shows the input, ~lv 0 overrides\r\n");
    else app_servos_on();
  }
  else if (line[0] == 'l' && line[1] == 'v') cmd_lv(line + 2);
  else if (!strcmp(line, "off"))  { app_servos_off(); for (uint8_t i = 12; i < SERVO_COUNT; i++) board_servo_write(i, 0); }
  else if (!strcmp(line, "v"))    cmd_power();
  else if (!strcmp(line, "link"))
  {
    uint32_t rx, err, lost;
    uint8_t st = link_state(&rx, &err, &lost);
    con_printf("serial link on the 4-pin header (115200 baud): %s; %lu bytes received, %lu line errors, %lu dropped\r\n",
               st == 2 ? "open" : st == 1 ? "waiting for the line @nanobot" : "off (pins in use by ~x)",
               (unsigned long)rx, (unsigned long)err, (unsigned long)lost);
  }
  else if (!strcmp(line, "s"))    cmd_servos();
  else if (line[0] == 't')       thermal_cmd(line + 1);
  else if (line[0] == 'x' && (line[1] == '\0' || line[1] == ' '))  dxl_cmd(line + 1);
  else if (line[0] == 'p' && line[1] >= '0' && line[1] <= '9')
  {
    char *end; unsigned long n = strtoul(line + 1, &end, 10); unsigned long us = strtoul(end, NULL, 10);
    if (n < 1 || n > SERVO_COUNT) con_printf("header number is 1 to 16\r\n"); else board_servo_write((uint8_t)(n - 1), us);
  }
  else if (!strcmp(line, "dfu"))
  {
    app_servos_off();
    con_printf("rebooting into the bootloader\r\n");
    for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 50U; ) usb_poll();
    board_enter_bootloader();
  }
  else con_printf("unknown board command '~%s' (~? lists them)\r\n", line);
}

int main(void)
{
  static char line[32];
  static uint8_t len = 0, board_line = 0, line_start = 1;
  bootloader_check();
  /* The ROM bootloader can hand over to this firmware without a reset, leaving address 0
   * mapped to the ROM. Point the interrupt vectors at this firmware explicitly. */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  SYSCFG->MEMRMP &= ~SYSCFG_MEMRMP_MEM_MODE;
  SCB->VTOR = 0x08000000UL;
  HAL_Init();
  clocks_init();
  gpio_init();
  i2c4_init();
  servo_init();
  usb_init();
  link_init();
  app_init();
  /* Stand up at power-on: after half a second for the rails to settle, switch the servos on
   * one at a time at the neutral pose (80 ms apart, so their start-up surges do not add up). */
  for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 500U; ) usb_poll();
  int boot_mv = input_mv();
  if (boot_mv >= 0 && boot_mv < lv_mv)
  {
    lv_tripped = 1;          /* e.g. a power bank that fell back to 5 V: stay limp */
    for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 1500U; ) usb_poll();   /* give a console time to connect */
    con_printf("input %d.%02d V is below the %ld.%02ld V cutoff: servos stay off (~lv 0 overrides, then ~on)\r\n",
               boot_mv / 1000, (boot_mv % 1000) / 10, (long)(lv_mv / 1000), (long)((lv_mv % 1000) / 10));
  }
  else app_servos_on();
  for (;;)
  {
    usb_poll();
    int c = usb_getc();
    if (c < 0) c = link_getc();          /* the Pi's serial link is a second console */
    if (c >= 0)
    {
      if (board_line)
      {
        if (c == '\r' || c == '\n') { line[len] = 0; len = 0; board_line = 0; line_start = 1; usb_write("\r\n", 2); cmd_board(line); }
        else if ((c == '\b' || c == 0x7F) && len > 0) { len--; usb_write("\b \b", 3); }
        else if (c >= ' ' && c < 0x7F && len < sizeof line - 1) { line[len++] = (char)c; char e = (char)c; usb_write(&e, 1); }
      }
      else if (line_start && c == '~') { board_line = 1; len = 0; usb_write("~", 1); }
      else { app_char((char)c); line_start = (c == '\r' || c == '\n'); }
    }
    app_poll();
    ina_poll();
    thermal_poll();
    HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, (HAL_GetTick() & 512U) ? GPIO_PIN_SET : GPIO_PIN_RESET);   /* 1 Hz heartbeat */
  }
}
