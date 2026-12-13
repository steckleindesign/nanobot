/* MLX90640 thermal camera (32 x 24) on the Qwiic socket J7, streamed raw to the laptop.
 *
 * The board only fetches: the camera's calibration EEPROM once, then each measured
 * sub-frame as it becomes ready. All the temperature maths is done on the laptop
 * (tools/thermal/thermal_stream.py), so nothing of Melexis' driver lives here.
 *
 * Bus: hardware I2C3 on PG7 (SCL) / PG8 (SDA), 400 kHz, pull-ups R64/R65 on the board.
 * The walking code's BNO085 level mode bit-bangs the same two pins, so the thermal
 * stream and level mode (L, I) cannot run at the same time: starting either one takes
 * the pins over.
 *
 * Reading is spread over many passes of the main loop (64 words, about 3 ms, per pass)
 * so the gait timing is hardly disturbed.
 *
 * Packets on the USB console, mixed in with the normal text:
 *   A5 5A 'T' type  len_lo len_hi  payload[len]  sum_lo sum_hi      (sum = 16-bit sum of the payload bytes)
 *   type 'E': payload = 832 EEPROM words, big-endian as the camera sends them
 *   type 'F': payload = 832 RAM words, then the control register, then the sub-page number (834 words)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "board.h"

#define MLX_ADDR     (0x33 << 1)
#define MLX_WORDS    832U
#define CHUNK_WORDS  64U

static I2C_HandleTypeDef hi2c3;
static uint8_t  state;                      /* 0 off, 1 waiting for a new sub-frame, 2 reading it */
static uint8_t  buf[(MLX_WORDS + 2U) * 2U];
static uint16_t idx;
static uint32_t t_last;
static uint32_t n_sent, n_skipped, n_overrun, n_err;
static uint8_t  err_run;

static void say(const char *s) { usb_write(s, (uint32_t)strlen(s)); }

static void bus_start(void)
{
  GPIO_InitTypeDef g = { 0 };
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_I2C3_CLK_ENABLE();
  g.Pin = GPIO_PIN_7 | GPIO_PIN_8; g.Mode = GPIO_MODE_AF_OD; g.Pull = GPIO_NOPULL;
  g.Speed = GPIO_SPEED_FREQ_MEDIUM; g.Alternate = GPIO_AF4_I2C3;
  HAL_GPIO_Init(GPIOG, &g);
  hi2c3.Instance = I2C3;
  HAL_I2C_DeInit(&hi2c3);                           /* start clean each time: level mode may have used the pins as GPIO */
  hi2c3.Init.Timing = 0x0010061A;                   /* 400 kHz from 16 MHz */
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  HAL_I2C_Init(&hi2c3);
}

static int rd(uint16_t reg, uint8_t *p, uint16_t words)
{
  return HAL_I2C_Mem_Read(&hi2c3, MLX_ADDR, reg, I2C_MEMADD_SIZE_16BIT, p, (uint16_t)(words * 2U), 30) == HAL_OK ? 0 : -1;
}

static int wr(uint16_t reg, uint16_t v)
{
  uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
  return HAL_I2C_Mem_Write(&hi2c3, MLX_ADDR, reg, I2C_MEMADD_SIZE_16BIT, b, 2, 10) == HAL_OK ? 0 : -1;
}

/* Queue one packet, whole or not at all. wait_ms: how long to let the console drain first. */
static int packet(char type, const uint8_t *p, uint16_t n, uint32_t wait_ms)
{
  uint8_t h[6] = { 0xA5, 0x5A, 'T', (uint8_t)type, (uint8_t)n, (uint8_t)(n >> 8) }, t[2];
  uint16_t sum = 0;
  uint32_t t0 = HAL_GetTick();
  while (usb_tx_free() < (uint32_t)n + 8U)
  {
    if (HAL_GetTick() - t0 >= wait_ms) return -1;
    usb_poll();
  }
  for (uint16_t i = 0; i < n; i++) sum = (uint16_t)(sum + p[i]);
  t[0] = (uint8_t)sum; t[1] = (uint8_t)(sum >> 8);
  link_hold(1);                                  /* binary frames go to USB only, not to the Pi's serial link */
  usb_write((const char *)h, 6); usb_write((const char *)p, n); usb_write((const char *)t, 2);
  link_hold(0);
  return 0;
}

static int send_eeprom(void)
{
  for (uint16_t i = 0; i < MLX_WORDS; i += CHUNK_WORDS)
  {
    if (rd((uint16_t)(0x2400U + i), buf + 2U * i, CHUNK_WORDS)) return -1;
    usb_poll();
  }
  return packet('E', buf, (uint16_t)(MLX_WORDS * 2U), 500);
}

static void status(void)
{
  char b[160];
  int n = snprintf(b, sizeof b, "thermal: %s, %lu frames sent, %lu skipped (console busy), %lu re-read, %lu bus errors\r\n",
                   state ? "streaming" : "off", (unsigned long)n_sent, (unsigned long)n_skipped,
                   (unsigned long)n_overrun, (unsigned long)n_err);
  if (n > 0) usb_write(b, (uint32_t)n);
}

void thermal_cmd(const char *arg)                 /* the text after ~t */
{
  static const uint8_t hz[6] = { 0, 1, 2, 4, 8, 16 };      /* refresh-rate codes 1..5 (code 0 = 0.5 Hz, not offered) */
  if (arg[0] == '\0' || arg[0] == '?') { status(); say("  ~t<hz>  start: 1, 2, 4, 8 or 16 sub-frames a second   ~t0  stop   ~te  send the calibration again\r\n"); return; }
  if (arg[0] == 'e') { bus_start(); say(send_eeprom() ? "thermal: camera not answering on the Qwiic socket (address 0x33)\r\n" : "thermal: calibration sent\r\n"); return; }
  int want = atoi(arg), code = -1;
  if (want == 0 && arg[0] == '0') { state = 0; say("thermal: stopped\r\n"); return; }
  for (int i = 1; i < 6; i++) if (hz[i] == want) code = i;
  if (code < 0) { say("thermal: rate must be 1, 2, 4, 8 or 16 (0 stops)\r\n"); return; }
  uint8_t c[2];
  state = 0;
  bus_start();
  if (send_eeprom() || rd(0x800D, c, 1)) { say("thermal: camera not answering on the Qwiic socket (address 0x33)\r\n"); return; }
  uint16_t ctrl = (uint16_t)((c[0] << 8) | c[1]);
  ctrl = (uint16_t)((ctrl & ~0x0380U) | ((uint16_t)code << 7));
  if (wr(0x800D, ctrl)) { say("thermal: could not set the refresh rate\r\n"); return; }
  n_sent = n_skipped = n_overrun = n_err = 0; err_run = 0;
  state = 1; t_last = HAL_GetTick();
  say("thermal: streaming\r\n");
}

static void bus_error(void)
{
  n_err++;
  state = 1;
  if (++err_run >= 20) { state = 0; say("thermal: camera stopped answering, stream off\r\n"); }
}

void thermal_poll(void)
{
  uint8_t s[2], c[2];
  if (state == 1)
  {
    uint32_t now = HAL_GetTick();
    if (now - t_last < 3U) return;
    t_last = now;
    if (rd(0x8000, s, 1)) { bus_error(); return; }
    if (!(s[1] & 0x08)) return;                                /* no new sub-frame yet */
    if (wr(0x8000, 0x0030)) { bus_error(); return; }           /* clear "new data", keep overwrite enabled */
    idx = 0; state = 2;
    return;
  }
  if (state == 2)
  {
    uint16_t n = (uint16_t)(MLX_WORDS - idx); if (n > CHUNK_WORDS) n = CHUNK_WORDS;
    if (rd((uint16_t)(0x0400U + idx), buf + 2U * idx, n)) { bus_error(); return; }
    idx = (uint16_t)(idx + n);
    if (idx < MLX_WORDS) return;
    if (rd(0x8000, s, 1) || rd(0x800D, c, 1)) { bus_error(); return; }
    err_run = 0;
    state = 1;
    if (s[1] & 0x08) { n_overrun++; return; }                  /* the camera wrote the next sub-frame during the read: take that one */
    buf[MLX_WORDS * 2U] = c[0]; buf[MLX_WORDS * 2U + 1U] = c[1];
    buf[MLX_WORDS * 2U + 2U] = 0; buf[MLX_WORDS * 2U + 3U] = (uint8_t)(s[1] & 0x01);
    if (packet('F', buf, (uint16_t)sizeof buf, 0)) n_skipped++; else n_sent++;
  }
}
