/* Assembly aid, not a walking firmware (make ROBOT=center). Written 2026-12-16 for building up a new
 * robot (first use: rev E with twelve MG90S): every servo header is held at 1500 us, so horns, brackets
 * and links can be fitted with each servo at the middle of its travel. It knows nothing about any
 * robot's calibration and never moves a servo anywhere else.
 *   c   all headers to 1500 us (also done at power-on, one servo every 80 ms)
 *   o   all headers off (servos limp)
 * The board commands still work: ~p<n> <us> for one header, ~s to list, ~off, ~on, ~v, ~dfu. */
#include <string.h>
#include "board.h"

#define HEADERS    16U
#define CENTER_US  1500U

const char app_build[] = "center (assembly aid: every servo header held at 1500 us, no walking code)";
static uint8_t live;

static void say(const char *s) { usb_write(s, (uint32_t)strlen(s)); }

void app_init(void) { }
void app_poll(void) { }

void app_servos_on(void)
{
  for (uint8_t i = 0; i < HEADERS; i++)
  {
    board_servo_write(i, CENTER_US);
    for (uint32_t t = HAL_GetTick(); HAL_GetTick() - t < 80U; ) usb_poll();   /* spread the start-up surges */
  }
  live = 1;
}

void app_servos_off(void)
{
  for (uint8_t i = 0; i < HEADERS; i++) board_servo_write(i, 0);
  live = 0;
}

uint8_t app_servos_live(void) { return live; }

void app_char(char c)
{
  if (c == 'c')      { app_servos_on();  say("all 16 headers at 1500 us\r\n"); }
  else if (c == 'o') { app_servos_off(); say("all headers off (limp)\r\n"); }
  else if (c == '?') say("assembly aid:  c  all headers to 1500 us   o  all off (limp)   ~?  board commands\r\n");
}
