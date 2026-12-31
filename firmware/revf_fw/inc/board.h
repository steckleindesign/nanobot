/* nanobot rev F board support (STM32G474RBT6). Pins as in hardware/rev_f/pinmap.py. */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
#include "stm32g4xx_hal.h"
#include "hw.h"
void     usb_init(void);
int      usb_getc(void);
void     usb_write(const char *s, uint32_t n);
void     usb_poll(void);
void     usb_stop(void);
uint32_t usb_tx_free(void);
void     link_init(void);                        /* serial link to the Pi (UART4, link.c) */
int      link_getc(void);
void     link_write(const char *s, uint32_t n);
uint8_t  link_state(uint32_t *rx, uint32_t *err, uint32_t *lost);
void     dxl_init(void);
void     dxl_cmd(const char *arg);               /* ~x...: servo bus tools (dxl.c) */
void     board_enter_bootloader(void);
extern const char app_build[];
void     app_init(void);
void     app_char(char c);
void     app_poll(void);
void     app_servos_off(void);
uint8_t  app_servos_live(void);
#endif
