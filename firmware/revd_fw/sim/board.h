/* Desktop stand-in for inc/board.h: lets src/app.c (the walking code) be compiled and run on the
 * laptop, with simulated time and no hardware. Used by sim.c to check gaits before the robot runs them. */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
#include <stddef.h>
typedef struct { volatile uint32_t BSRR, BRR, IDR; } GPIO_TypeDef;
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
typedef struct { volatile uint32_t CYCCNT, CTRL; } DWT_Type;
typedef struct { volatile uint32_t DEMCR; } CoreDebug_Type;
extern GPIO_TypeDef sim_gpiog; extern DWT_Type sim_dwt; extern CoreDebug_Type sim_cd; extern uint32_t SystemCoreClock;
#define GPIOG (&sim_gpiog)
#define DWT (&sim_dwt)
#define CoreDebug (&sim_cd)
#define GPIO_PIN_7 0x80u
#define GPIO_PIN_8 0x100u
#define GPIO_MODE_OUTPUT_OD 0
#define GPIO_PULLUP 0
#define GPIO_SPEED_FREQ_LOW 0
#define DWT_CTRL_CYCCNTENA_Msk 1u
#define CoreDebug_DEMCR_TRCENA_Msk 1u
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
uint32_t HAL_GetTick(void);
void     HAL_Delay(uint32_t ms);
void     HAL_GPIO_Init(GPIO_TypeDef *p, GPIO_InitTypeDef *g);
void     usb_write(const char *s, uint32_t n);
void     usb_poll(void);
void     board_servo_write(uint8_t n, uint32_t us);
extern const char app_build[];
void     app_init(void);
void     app_char(char c);
void     app_poll(void);
void     app_servos_on(void);
void     app_servos_off(void);
uint8_t  app_servos_live(void);
#endif
