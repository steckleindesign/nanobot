/* What the walking code (src/app.c) needs from the board. Implemented by src/main.c + src/dxl.c on the robot and by sim/sim.c on the desk. */
#ifndef HW_H
#define HW_H
#include <stdint.h>
uint32_t hw_ms(void);
void     con_write(const char *s, uint32_t n);
void     hw_idle(void);                                       /* keep USB alive during a wait */
/* power */
void     hw_rails(uint8_t on);                                /* both servo supplies */
uint8_t  hw_rails_good(void);
void     hw_leg_power(uint8_t leg, uint8_t on);               /* leg 0..3 */
uint8_t  hw_leg_fault(void);
int      hw_leg_ma(uint8_t leg);
void     hw_tool_power(uint8_t on);                           /* supply of the three hobby-servo outputs */
void     hw_tool_pwm(uint8_t ch, uint16_t us);                /* ch 0..2; 0 = no pulses */
int      hw_tool_ma(uint8_t ch);
/* bus servos: the bus is chosen from the ID (leg 1 and 2 = bus A, leg 3 and 4 = bus B). 0 = ok */
int      dxl_ping(uint8_t id, uint16_t *model);
int      dxl_read(uint8_t id, uint16_t addr, uint8_t len, int32_t *val);
int      dxl_write(uint8_t id, uint16_t addr, uint8_t len, int32_t val);
void     dxl_goal(const uint8_t *id, const int32_t *pos, uint8_t n);   /* goal positions for many servos at once, no replies */
/* settings kept over power-off */
int      hw_store_read(void *buf, uint32_t n);                /* 0 = found */
int      hw_store_write(const void *buf, uint32_t n);
#endif
