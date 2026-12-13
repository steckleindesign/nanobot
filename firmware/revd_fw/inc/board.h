/* nanobot rev D board support (STM32G474QBT6). */
#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
#include "stm32g4xx_hal.h"
void     usb_init(void);
int      usb_getc(void);                         /* next received char, or -1 */
void     usb_write(const char *s, uint32_t n);   /* queued; never blocks */
void     usb_poll(void);                         /* call often from the main loop */
void     usb_stop(void);
uint32_t usb_tx_free(void);                      /* bytes that usb_write() will take right now without waiting */
void     link_init(void);                        /* serial link to the Pi on the 4-pin header J8 (link.c) */
void     link_stop(void);
int      link_getc(void);                        /* next char received over the link, or -1 */
void     link_write(const char *s, uint32_t n);  /* copy of the console output; dropped unless the link is open */
void     link_hold(uint8_t on);
uint8_t  link_state(uint32_t *rx, uint32_t *err, uint32_t *lost);   /* 0 off, 1 waiting for "@nanobot", 2 open */
void     thermal_cmd(const char *arg);           /* ~t...: MLX90640 thermal camera on the Qwiic socket (thermal.c) */
void     thermal_poll(void);
void     dxl_cmd(const char *arg);               /* ~x...: Dynamixel bus servos on the serial header J8 (dxl.c) */
void     board_enter_bootloader(void);           /* reset into the USB DFU bootloader */
void     board_servo_write(uint8_t n, uint32_t us);   /* output n = 0..15 (header n + 1); us 500-2500, 0 = no pulses */
/* walking code (app.c) */
extern const char app_build[];                 /* which robot this firmware was built for (make ROBOT=...) */
void     app_init(void);
void     app_char(char c);                       /* one received console character */
void     app_poll(void);                         /* call often: runs moves and gaits */
void     app_servos_on(void);
void     app_servos_off(void);
uint8_t  app_servos_live(void);
#endif
