/* nanobot rev F firmware, board layer: USB console, Pi link, power switching, current readings, claw and light outputs,
 * settings in flash, reboot into the USB bootloader. The walking code is app.c; console lines that start with ~ are handled
 * here, everything else is passed to it. Runs on the 16 MHz internal oscillator (the crystal is not used yet).
 * Written 2026-12-26, before the boards arrived: NOT YET RUN ON HARDWARE.
 *
 * Nothing is powered at start-up: the servo supplies, the four leg switches and the tool supply all stay off until
 * the walking code's "on" (or ~rails / ~leg / ~tool here).
 * Not in yet: the IMU (ICM-42670-P on SPI1), the two I2C sockets, USB-C power controller. The input monitor U104 is not fitted. */
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board.h"

#define BOOT_MAGIC_ADDR  0x20010000UL       /* just above the linker's RAM region, survives a reset */
#define BOOT_MAGIC       0xB007B007UL

void SysTick_Handler(void) { HAL_IncTick(); }
uint32_t hw_ms(void) { return HAL_GetTick(); }
void hw_idle(void) { usb_poll(); }
void con_write(const char *s, uint32_t n) { usb_write(s, n); }      /* usb_write copies to the Pi link as well */

static void con_printf(const char *fmt, ...)
{
  char b[400]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  if (n > (int)sizeof b - 1) n = sizeof b - 1;
  if (n > 0) usb_write(b, (uint32_t)n);
}

void board_enter_bootloader(void)
{
  usb_stop();
  HAL_Delay(200);
  *(volatile uint32_t *)BOOT_MAGIC_ADDR = BOOT_MAGIC;
  NVIC_SystemReset();
}
static void bootloader_check(void)
{
  volatile uint32_t *m = (volatile uint32_t *)BOOT_MAGIC_ADDR;
  if (*m != BOOT_MAGIC) return;
  *m = 0;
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

/* ---- pins ---- */
static GPIO_TypeDef *const LEG_PORT = GPIOB;
static const uint16_t LEG_PIN[4] = { GPIO_PIN_6, GPIO_PIN_7, GPIO_PIN_13, GPIO_PIN_15 };   /* LEG_EN1..4, high = on */
#define SRV_OFF  GPIOC, GPIO_PIN_3      /* high (and the pull-up at reset) = both servo supplies off */
#define SRV_PG   GPIOC, GPIO_PIN_14     /* high = both supplies good */
#define LEG_FLT  GPIOC, GPIO_PIN_13     /* low = a leg or tool switch reports a fault */
#define TOOL_EN  GPIOC, GPIO_PIN_9      /* high = supply of J21-J23 on */
#define LED1     GPIOC, GPIO_PIN_12
#define LED2     GPIOC, GPIO_PIN_15

static void out(GPIO_TypeDef *p, uint32_t pins, GPIO_PinState start)
{
  GPIO_InitTypeDef g = { 0 };
  HAL_GPIO_WritePin(p, (uint16_t)pins, start);                    /* level first, then make it an output */
  g.Pin = pins; g.Mode = GPIO_MODE_OUTPUT_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(p, &g);
}
static void gpio_init(void)
{
  GPIO_InitTypeDef g = { 0 };
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE(); __HAL_RCC_GPIOC_CLK_ENABLE(); __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();
  PWR->CR3 |= PWR_CR3_UCPD_DBDIS;                                 /* PB6 (leg 1 enable) is a USB-C "dead battery" pin until this is set */
  out(GPIOC, GPIO_PIN_3, GPIO_PIN_SET);                           /* servo supplies off */
  out(GPIOB, GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_13 | GPIO_PIN_15, GPIO_PIN_RESET);
  out(GPIOC, GPIO_PIN_9 | GPIO_PIN_12 | GPIO_PIN_15, GPIO_PIN_RESET);
  g.Pin = GPIO_PIN_13 | GPIO_PIN_14; g.Mode = GPIO_MODE_INPUT; g.Pull = GPIO_NOPULL;   /* both have pull-ups on the board */
  HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_0; g.Mode = GPIO_MODE_ANALOG; HAL_GPIO_Init(GPIOA, &g);              /* current readings */
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_5; HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_12; HAL_GPIO_Init(GPIOB, &g);
}

void hw_rails(uint8_t on) { HAL_GPIO_WritePin(SRV_OFF, on ? GPIO_PIN_RESET : GPIO_PIN_SET); }
uint8_t hw_rails_good(void) { return HAL_GPIO_ReadPin(SRV_PG) == GPIO_PIN_SET && HAL_GPIO_ReadPin(SRV_OFF) == GPIO_PIN_RESET; }
void hw_leg_power(uint8_t leg, uint8_t on) { if (leg < 4) HAL_GPIO_WritePin(LEG_PORT, LEG_PIN[leg], on ? GPIO_PIN_SET : GPIO_PIN_RESET); }
uint8_t hw_leg_fault(void) { return HAL_GPIO_ReadPin(LEG_FLT) == GPIO_PIN_RESET; }

/* ---- hobby-servo outputs J21-J23 (TIM8 CH1-3 on PC6-8, 50 Hz) and the two light outputs J24, J25 (TIM3 CH1-2 on PB4, PB5, 1 kHz) ---- */
static void pwm_init(void)
{
  GPIO_InitTypeDef g = { 0 };
  const uint32_t m = (6UL << 4) | (1UL << 3);                     /* PWM mode 1, compare preload */
  __HAL_RCC_TIM8_CLK_ENABLE(); __HAL_RCC_TIM3_CLK_ENABLE();
  TIM8->PSC = SystemCoreClock / 1000000UL - 1UL; TIM8->ARR = 20000UL - 1UL;
  TIM8->CCMR1 = m | (m << 8); TIM8->CCMR2 = m; TIM8->CCR1 = TIM8->CCR2 = TIM8->CCR3 = 0;
  TIM8->CCER = 0x0111UL; TIM8->BDTR |= TIM_BDTR_MOE; TIM8->CR1 = TIM_CR1_ARPE; TIM8->EGR = TIM_EGR_UG; TIM8->CR1 |= TIM_CR1_CEN;
  TIM3->PSC = SystemCoreClock / 1000000UL - 1UL; TIM3->ARR = 1000UL - 1UL;
  TIM3->CCMR1 = m | (m << 8); TIM3->CCR1 = TIM3->CCR2 = 0;
  TIM3->CCER = 0x0011UL; TIM3->CR1 = TIM_CR1_ARPE; TIM3->EGR = TIM_EGR_UG; TIM3->CR1 |= TIM_CR1_CEN;
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_LOW;
  g.Pin = GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_8; g.Alternate = GPIO_AF4_TIM8; HAL_GPIO_Init(GPIOC, &g);
  g.Pin = GPIO_PIN_4 | GPIO_PIN_5; g.Alternate = GPIO_AF2_TIM3; HAL_GPIO_Init(GPIOB, &g);
}
static uint8_t tool_on;
void hw_tool_power(uint8_t on)
{
  if (!on) { TIM8->CCR1 = TIM8->CCR2 = TIM8->CCR3 = 0; }           /* signal pins low before the supply goes: no back-feeding an unpowered servo */
  HAL_GPIO_WritePin(TOOL_EN, on ? GPIO_PIN_SET : GPIO_PIN_RESET); tool_on = on;
}
void hw_tool_pwm(uint8_t ch, uint16_t us)
{
  if (ch > 2) return;
  if (!tool_on) us = 0;
  if (us && us < 500) us = 500; if (us > 2500) us = 2500;
  (&TIM8->CCR1)[ch] = us;
}
static void light(uint8_t ch, uint32_t pct) { if (pct > 100) pct = 100; (&TIM3->CCR1)[ch & 1] = pct * 10; }

/* ---- current readings: one conversion at a time, 12 bit, 3.3 V full scale ---- */
static void adc_init(void)
{
  __HAL_RCC_ADC12_CLK_ENABLE();
  ADC12_COMMON->CCR = (ADC12_COMMON->CCR & ~ADC_CCR_CKMODE) | (3UL << ADC_CCR_CKMODE_Pos);    /* bus clock / 4 = 4 MHz */
  ADC_TypeDef *const a[2] = { ADC1, ADC2 };
  for (int k = 0; k < 2; k++)
  {
    a[k]->CR &= ~ADC_CR_DEEPPWD; a[k]->CR |= ADC_CR_ADVREGEN; HAL_Delay(2);
    a[k]->CR &= ~ADC_CR_ADCALDIF; a[k]->CR |= ADC_CR_ADCAL;
    for (uint32_t t = HAL_GetTick(); (a[k]->CR & ADC_CR_ADCAL) && HAL_GetTick() - t < 20; ) { }
    HAL_Delay(1);
    a[k]->ISR = ADC_ISR_ADRDY; a[k]->CR |= ADC_CR_ADEN;
    for (uint32_t t = HAL_GetTick(); !(a[k]->ISR & ADC_ISR_ADRDY) && HAL_GetTick() - t < 20; ) { }
    a[k]->SMPR1 = 0x36DB6DB6UL; a[k]->SMPR2 = 0x06DB6DB6UL;       /* 247.5 clock sample time on every channel: the sources are high impedance */
  }
}
static int adc_mv(ADC_TypeDef *a, uint8_t ch)
{
  uint32_t sum = 0;
  for (int k = 0; k < 4; k++)
  {
    a->SQR1 = (uint32_t)ch << ADC_SQR1_SQ1_Pos; a->ISR = ADC_ISR_EOC; a->CR |= ADC_CR_ADSTART;
    for (uint32_t t = HAL_GetTick(); !(a->ISR & ADC_ISR_EOC); ) if (HAL_GetTick() - t > 3) return -1;
    sum += a->DR & 0xFFFU;
  }
  return (int)(sum * 3300U / (4U * 4095U));
}
int hw_leg_ma(uint8_t leg)  { static const uint8_t ch[4] = { 1, 6, 7, 8 };  int mv = leg < 4 ? adc_mv(ADC1, ch[leg]) : -1; return mv < 0 ? -1 : mv * 1000 / 121; }   /* 0.121 V per A */
int hw_tool_ma(uint8_t n)   { static const uint8_t ch[3] = { 15, 12, 11 };  int mv = n < 3 ? adc_mv(ADC1, ch[n]) : -1;   return mv < 0 ? -1 : mv * 10 / 25; }      /* 2.5 V per A */
static int usb_ma(void)     { int mv = adc_mv(ADC2, 12); return mv < 0 ? -1 : mv * 1000 / 173; }                                                                    /* 0.173 V per A */
static int tool_id_mv(void) { return adc_mv(ADC2, 11); }

/* ---- settings: one record in the last flash page ---- */
#define STORE_MAGIC 0x53465652UL
static uint32_t store_addr(uint32_t *page, uint32_t *bank, uint32_t *size)
{
  uint32_t dual = FLASH->OPTR & FLASH_OPTR_DBANK, psz = dual ? 0x800UL : 0x1000UL, addr = 0x08000000UL + FLASH_SIZE - psz;
  *size = psz;
  if (dual && addr >= 0x08000000UL + FLASH_BANK_SIZE) { *bank = FLASH_BANK_2; *page = (addr - 0x08000000UL - FLASH_BANK_SIZE) / psz; }
  else { *bank = FLASH_BANK_1; *page = (addr - 0x08000000UL) / psz; }
  return addr;
}
int hw_store_read(void *buf, uint32_t n)
{
  uint32_t page, bank, size; const uint32_t *p = (const uint32_t *)store_addr(&page, &bank, &size);
  if (p[0] != STORE_MAGIC || p[1] != n) return 1;
  memcpy(buf, p + 2, n); return 0;
}
int hw_store_write(const void *buf, uint32_t n)
{
  static uint32_t w[66]; uint32_t page, bank, size, err = 0, addr = store_addr(&page, &bank, &size);
  if (n > sizeof w - 8) return 1;
  memset(w, 0xFF, sizeof w); w[0] = STORE_MAGIC; w[1] = n; memcpy(w + 2, buf, n);
  FLASH_EraseInitTypeDef e = { 0 }; e.TypeErase = FLASH_TYPEERASE_PAGES; e.Banks = bank; e.Page = page; e.NbPages = 1;
  HAL_FLASH_Unlock();
  int bad = HAL_FLASHEx_Erase(&e, &err) != HAL_OK;
  for (uint32_t i = 0; !bad && i < (n + 8 + 7) / 8; i++)
    bad = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i * 8, (uint64_t)w[2 * i] | ((uint64_t)w[2 * i + 1] << 32)) != HAL_OK;
  HAL_FLASH_Lock();
  return bad || hw_store_read(w, n) || memcmp(w, buf, n);
}

/* ---- board commands ---- */
static void cmd_power(void)
{
  con_printf("servo supplies: %s, %s    leg/tool switch fault: %s\r\n", HAL_GPIO_ReadPin(SRV_OFF) == GPIO_PIN_RESET ? "asked on" : "off",
             HAL_GPIO_ReadPin(SRV_PG) == GPIO_PIN_SET ? "good" : "not good (off, slide switch at OFF, or input under 7.7 V)", hw_leg_fault() ? "YES" : "no");
  for (uint8_t i = 0; i < 4; i++) con_printf("leg %d (J1%d): %s, %d mA\r\n", i + 1, i + 1, (LEG_PORT->ODR & LEG_PIN[i]) ? "on" : "off", hw_leg_ma(i));
  con_printf("tools (J21-J23): %s, %d / %d / %d mA    tool ID pin %d mV\r\n", tool_on ? "on" : "off", hw_tool_ma(0), hw_tool_ma(1), hw_tool_ma(2), tool_id_mv());
  con_printf("USB-C power input: %d mA    lights %lu %% / %lu %%\r\n", usb_ma(), (unsigned long)(TIM3->CCR1 / 10), (unsigned long)(TIM3->CCR2 / 10));
  con_printf("input voltage and total current: not available (monitor U104 not fitted)\r\n");
}

static void cmd_board(char *line)
{
  int a, b;
  if (!strcmp(line, "?"))
    con_printf("board commands (rev F):\r\n"
               "  ~id            which robot this firmware is for        ~p        power: supplies, leg currents, faults\r\n"
               "  ~rails on|off  both servo supplies                     ~leg <1-4> on|off   one leg's switch\r\n"
               "  ~tool on|off   supply of the claw/tool sockets         ~s <1-3> <us>       pulse on J21/J22/J23 (0 = none)\r\n"
               "  ~l <0-100> [0-100]   front lights, per cent (one value = both)\r\n"
               "  ~x ...         servo bus tools (~x alone for help)     ~link     state of the link to the Pi\r\n"
               "  ~off           everything off                          ~dfu      reboot into the USB bootloader\r\n");
  else if (!strcmp(line, "id")) con_printf("nanobot rev F, built for the %s robot (" __DATE__ " " __TIME__ ")\r\n", app_build);
  else if (!strcmp(line, "p")) cmd_power();
  else if (!strcmp(line, "rails on")) { hw_rails(1); for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 300U && !hw_rails_good(); ) usb_poll(); con_printf(hw_rails_good() ? "servo supplies good\r\n" : "servo supplies did NOT come up\r\n"); }
  else if (!strcmp(line, "rails off") || !strcmp(line, "off"))
  {
    app_servos_off();
    for (uint8_t i = 0; i < 4; i++) hw_leg_power(i, 0);
    hw_tool_power(0); hw_rails(0); light(0, 0); light(1, 0);
    con_printf("off\r\n");
  }
  else if (sscanf(line, "leg %d o%c", &a, (char *)&b) == 2 && a >= 1 && a <= 4) { hw_leg_power((uint8_t)(a - 1), (char)b == 'n'); con_printf("leg %d %s\r\n", a, (char)b == 'n' ? "on" : "off"); }
  else if (!strcmp(line, "tool on")) { hw_tool_power(1); con_printf("tool supply on\r\n"); }
  else if (!strcmp(line, "tool off")) { hw_tool_power(0); con_printf("tool supply off\r\n"); }
  else if (sscanf(line, "s %d %d", &a, &b) == 2 && a >= 1 && a <= 3) { if (!tool_on) con_printf("tool supply is off: ~tool on first\r\n"); else hw_tool_pwm((uint8_t)(a - 1), (uint16_t)b); }
  else if ((a = 0, b = -1, sscanf(line, "l %d %d", &a, &b)) >= 1) { if (b < 0) b = a; light(0, (uint32_t)(a < 0 ? 0 : a)); light(1, (uint32_t)(b < 0 ? 0 : b)); }
  else if (line[0] == 'x') dxl_cmd(line + 1);
  else if (!strcmp(line, "link")) { uint32_t rx, er, lost; uint8_t s = link_state(&rx, &er, &lost); con_printf("Pi link: %s, %lu bytes in, %lu errors, %lu dropped\r\n", s == 2 ? "open" : "waiting for @nanobot", (unsigned long)rx, (unsigned long)er, (unsigned long)lost); }
  else if (!strcmp(line, "dfu"))
  {
    app_servos_off(); for (uint8_t i = 0; i < 4; i++) hw_leg_power(i, 0); hw_tool_power(0); hw_rails(0);
    con_printf("rebooting into the USB bootloader\r\n");
    for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 50U; ) usb_poll();
    board_enter_bootloader();
  }
  else con_printf("unknown board command '~%s' (~? lists them)\r\n", line);
}

int main(void)
{
  static char line[48];
  static uint8_t len = 0, board_line = 0, line_start = 1;
  bootloader_check();
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  SYSCFG->MEMRMP &= ~SYSCFG_MEMRMP_MEM_MODE;
  SCB->VTOR = 0x08000000UL;
  HAL_Init();
  clocks_init();
  gpio_init();
  pwm_init();
  adc_init();
  dxl_init();
  usb_init();
  link_init();
  app_init();
  for (;;)
  {
    usb_poll();
    int c = usb_getc();
    if (c < 0) c = link_getc();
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
    HAL_GPIO_WritePin(LED1, (HAL_GetTick() & 512U) ? GPIO_PIN_SET : GPIO_PIN_RESET);          /* 1 Hz heartbeat */
    HAL_GPIO_WritePin(LED2, app_servos_live() ? GPIO_PIN_SET : GPIO_PIN_RESET);              /* on while the legs are powered and held */
  }
}
