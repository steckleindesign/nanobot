/* Rev D bring-up: blink the status LED D30 on PE1 (high = on), about 2 Hz.
 * Bare metal, no libraries, runs on the 16 MHz internal oscillator the chip starts on.
 * Build: make      Flash over USB (hold BOOT, tap RST, release BOOT): make flash */
#define REG(a) (*(volatile unsigned long *)(a))
#define RCC_AHB2ENR  REG(0x4002104CUL)
#define GPIOE_MODER  REG(0x48001000UL)
#define GPIOE_BSRR   REG(0x48001018UL)

static void delay(volatile unsigned long n) { while (n--) { } }

void Reset_Handler(void)
{
  RCC_AHB2ENR |= 1UL << 4;                                  /* clock to port E */
  delay(100);
  GPIOE_MODER = (GPIOE_MODER & ~(3UL << 2)) | (1UL << 2);   /* PE1 = output */
  for (;;)
  {
    GPIOE_BSRR = 1UL << 1;        delay(400000);            /* on  */
    GPIOE_BSRR = 1UL << (1 + 16); delay(400000);            /* off */
  }
}

static void Default_Handler(void) { for (;;) { } }

__attribute__((section(".vectors"), used))
static void (*const vectors[16])(void) = {
  (void (*)(void))0x20004000UL,   /* initial stack pointer */
  Reset_Handler,
  Default_Handler, Default_Handler, Default_Handler, Default_Handler, Default_Handler,
  0, 0, 0, 0, Default_Handler, Default_Handler, 0, Default_Handler, Default_Handler,
};
