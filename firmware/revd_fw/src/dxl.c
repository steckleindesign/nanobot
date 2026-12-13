/* Dynamixel bus servos (XL330 and the rest of the X series, Protocol 2.0) on the 4-pin serial header J8.
 *
 * Bench driver for a test leg, written 2026-12-05 before any servo was on the desk: NOT YET RUN AGAINST HARDWARE.
 *
 * Wiring, rev D J8 (pin 1 = GND, 2 = +5 V servo rail B, 3 = TX): servo GND -> pin 1, servo VDD -> pin 2, servo DATA -> pin 3.
 * Pin 4 (RX) stays empty: USART3 runs single-wire (half duplex) on PC10, so data goes both ways on pin 3.
 * The 3-pin servo headers cannot be used: they sit behind the one-way 74HCT541 buffer.
 * PC10 drives 3.3 V levels; the servo runs from 5 V. Check the servo's input threshold before relying on this
 * (ROBOTIS' own 3.3 V boards put a 5 V buffer in between).
 *
 * Console (board layer):
 *   ~x                 help
 *   ~x scan            ping IDs 0-30 and list what answers        ~x baud <n>   bus speed (factory default 57600)
 *   ~x id <old> <new>  give a servo a new ID (one servo on the bus at a time when they all still have ID 1)
 *   ~x on <id> / ~x off <id>   torque on / off                    ~x g <id> <pos>   goal position, 0-4095 (2048 = centre)
 *   ~x r <id>          position, load, temperature, supply voltage
 *   ~x rd <id> <addr> <len>   and   ~x wr <id> <addr> <len> <value>   raw control-table access (len 1, 2 or 4)
 */
#include "board.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* X-series control table (ROBOTIS e-Manual, XL330-M288) */
#define A_MODEL        0     /* 2 bytes; XL330-M288 = 1200, XL330-M077 = 1190 */
#define A_ID           7
#define A_TORQUE       64
#define A_GOAL_POS     116   /* 4 */
#define A_LOAD         126   /* 2, signed: present current on the XL330, about 1 mA per count */
#define A_POS          132   /* 4, signed */
#define A_VOLT         144   /* 2, 0.1 V */
#define A_TEMP         146   /* 1, deg C */

#define I_PING  0x01
#define I_READ  0x02
#define I_WRITE 0x03

static uint8_t  ready;
static uint32_t baud = 57600;

static void say(const char *fmt, ...)
{
  char b[200];
  va_list ap; va_start(ap, fmt);
  int n = vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  if (n > (int)sizeof b - 1) n = sizeof b - 1;
  if (n > 0) usb_write(b, (uint32_t)n);
}

static void bus_init(void)
{
  link_stop();                                         /* the Pi's serial link uses the same pins */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin = GPIO_PIN_10; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOC, &g);
  USART3->CR1 = 0;
  USART3->CR2 = 0;
  USART3->CR3 = USART_CR3_HDSEL;                       /* single wire on TX; the pin is released whenever nothing is being sent */
  USART3->BRR = (HAL_RCC_GetPCLK1Freq() + baud / 2) / baud;
  USART3->CR1 = USART_CR1_UE | USART_CR1_TE;           /* receiver is switched on only while waiting for a reply */
  ready = 1;
}

static uint16_t crc16(const uint8_t *p, uint32_t n)    /* CRC-16, polynomial 0x8005, start 0, as Protocol 2.0 specifies */
{
  uint16_t c = 0;
  while (n--) {
    c ^= (uint16_t)(*p++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (uint16_t)((c << 1) ^ 0x8005) : (uint16_t)(c << 1);
  }
  return c;
}

static uint32_t us_now(void)                            /* microseconds from the 1 ms tick; good enough for timeouts */
{
  uint32_t ms, v;
  do { ms = HAL_GetTick(); v = SysTick->VAL; } while (ms != HAL_GetTick());
  return ms * 1000U + (SysTick->LOAD - v) / ((SysTick->LOAD + 1) / 1000U);
}

/* One request and its reply. Returns the number of reply parameter bytes (copied to out), or a negative code:
 * -1 no reply, -2 damaged reply, -3 the servo reported an error (code in *err). Blocks for at most a few ms.
 * Parameters containing FF FF FD would need byte stuffing, which is not done; positions and small values never do. */
static int transact(uint8_t id, uint8_t inst, const uint8_t *par, uint16_t npar, uint8_t *out, uint16_t maxout, uint8_t *err)
{
  uint8_t tx[32], rx[40];
  if (!ready) bus_init();
  if (npar > sizeof tx - 10) return -2;
  uint16_t len = (uint16_t)(npar + 3);
  tx[0] = 0xFF; tx[1] = 0xFF; tx[2] = 0xFD; tx[3] = 0x00; tx[4] = id; tx[5] = (uint8_t)len; tx[6] = (uint8_t)(len >> 8); tx[7] = inst;
  if (npar) memcpy(tx + 8, par, npar);
  uint16_t c = crc16(tx, 8U + npar);
  tx[8 + npar] = (uint8_t)c; tx[9 + npar] = (uint8_t)(c >> 8);
  uint32_t ntx = 10U + npar;

  USART3->CR1 &= ~USART_CR1_RE;                         /* do not hear our own bytes */
  for (uint32_t i = 0; i < ntx; i++) {
    uint32_t t0 = HAL_GetTick();
    while (!(USART3->ISR & USART_ISR_TXE)) if (HAL_GetTick() - t0 > 5) return -1;
    USART3->TDR = tx[i];
  }
  uint32_t t0 = HAL_GetTick();
  while (!(USART3->ISR & USART_ISR_TC)) if (HAL_GetTick() - t0 > 5) return -1;
  USART3->RQR = USART_RQR_RXFRQ;
  USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  USART3->CR1 |= USART_CR1_RE;

  uint32_t n = 0, need = 11, start = us_now(), byte_us = 12000000U / baud;
  uint32_t limit = 3000 + 20 * byte_us;                 /* servo's return delay is 0.5 ms from the factory */
  while (n < need && (uint32_t)(us_now() - start) < limit) {
    if (USART3->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    if (!(USART3->ISR & USART_ISR_RXNE)) continue;
    uint8_t b = (uint8_t)USART3->RDR;
    static const uint8_t hdr[4] = { 0xFF, 0xFF, 0xFD, 0x00 };
    if (n < 4 && b != hdr[n]) { n = (b == 0xFF) ? 1 : 0; continue; }     /* hunt for the header */
    rx[n++] = b;
    if (n == 7) {
      uint32_t l = rx[5] | ((uint32_t)rx[6] << 8);
      if (l < 4 || l + 7 > sizeof rx) { USART3->CR1 &= ~USART_CR1_RE; return -2; }
      need = l + 7; limit += (need - 11) * byte_us;
    }
  }
  USART3->CR1 &= ~USART_CR1_RE;
  if (n == 0) return -1;
  if (n < need) return -2;
  uint16_t got = (uint16_t)(rx[need - 2] | (rx[need - 1] << 8));
  if (crc16(rx, need - 2) != got || rx[7] != 0x55) return -2;
  if (err) *err = rx[8];
  if (rx[8] & 0x7F) return -3;
  uint16_t np = (uint16_t)(need - 11);
  if (np > maxout) np = maxout;
  if (out && np) memcpy(out, rx + 9, np);
  return np;
}

static int rd(uint8_t id, uint16_t addr, uint16_t len, int32_t *val, uint8_t *err)
{
  uint8_t p[4] = { (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)len, (uint8_t)(len >> 8) }, o[4] = {0};
  int r = transact(id, I_READ, p, 4, o, 4, err);
  if (r < 0) return r;
  if (r != (int)len) return -2;
  uint32_t u = o[0] | ((uint32_t)o[1] << 8) | ((uint32_t)o[2] << 16) | ((uint32_t)o[3] << 24);
  *val = (len == 1) ? (int32_t)(uint8_t)u : (len == 2) ? (int32_t)(int16_t)u : (int32_t)u;
  return 0;
}

static int wr(uint8_t id, uint16_t addr, uint16_t len, int32_t val, uint8_t *err)
{
  uint8_t p[6] = { (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24) };
  int r = transact(id, I_WRITE, p, (uint16_t)(2 + len), NULL, 0, err);
  return r < 0 ? r : 0;
}

static void report(int r, uint8_t err)
{
  if (r == -1)      say("no reply (check power, the data wire on J8 pin 3, the ID and ~x baud)\r\n");
  else if (r == -2) say("damaged reply (wrong baud, or two servos with the same ID answering at once)\r\n");
  else if (r == -3) say("servo refused: error code 0x%02X%s\r\n", err, (err & 0x7F) == 7 ? " (access: switch torque off first)" : (err & 0x7F) == 4 ? " (value out of range)" : "");
  else              say("ok\r\n");
}

void dxl_cmd(const char *a)
{
  while (*a == ' ') a++;
  char *e;
  uint8_t err = 0;
  int r;
  if (*a == '\0' || *a == '?') {
    say("Dynamixel on J8 (GND, +5V, DATA on pin 3), %lu baud. UNTESTED driver.\r\n"
        "  ~x scan   ~x baud <n>   ~x id <old> <new>   ~x on <id>   ~x off <id>\r\n", (unsigned long)baud);
    say("  ~x g <id> <0-4095>   ~x r <id>   ~x rd <id> <addr> <len>   ~x wr <id> <addr> <len> <value>\r\n");
  } else if (!strncmp(a, "scan", 4)) {
    int found = 0;
    for (int id = 0; id <= 30; id++) {
      uint8_t o[3];
      r = transact((uint8_t)id, I_PING, NULL, 0, o, 3, &err);
      if (r == 3) { say("  ID %d: model %u, firmware %u\r\n", id, (unsigned)(o[0] | (o[1] << 8)), o[2]); found++; }
      else if (r == -2 || r == -3) { say("  ID %d: answered, but the reply was bad\r\n", id); found++; }
      usb_poll();
    }
    if (!found) report(-1, 0); else say("%d found\r\n", found);
  } else if (!strncmp(a, "baud", 4)) {
    unsigned long b = strtoul(a + 4, NULL, 10);
    if (b >= 9600 && b <= 4000000) { baud = b; bus_init(); }
    say("bus speed %lu baud (this changes the board's side only)\r\n", (unsigned long)baud);
  } else if (!strncmp(a, "id", 2)) {
    unsigned long o = strtoul(a + 2, &e, 10), n = strtoul(e, NULL, 10);
    if (e == a + 2 || o > 252 || n > 252) { say("usage: ~x id <old> <new>, both 0-252\r\n"); return; }
    wr((uint8_t)o, A_TORQUE, 1, 0, &err);               /* the ID can only be changed with torque off */
    r = wr((uint8_t)o, A_ID, 1, (int32_t)n, &err);
    report(r, err);
  } else if (!strncmp(a, "on", 2) || !strncmp(a, "off", 3)) {
    int on = (a[1] == 'n');
    unsigned long id = strtoul(a + (on ? 2 : 3), NULL, 10);
    r = wr((uint8_t)id, A_TORQUE, 1, on, &err); report(r, err);
  } else if (a[0] == 'g' && (a[1] == ' ' || (a[1] >= '0' && a[1] <= '9'))) {
    unsigned long id = strtoul(a + 1, &e, 10); long pos = strtol(e, NULL, 10);
    if (pos < 0 || pos > 4095) { say("position is 0 to 4095 (2048 = centre, 11.4 counts per degree)\r\n"); return; }
    r = wr((uint8_t)id, A_GOAL_POS, 4, pos, &err); report(r, err);
  } else if (!strncmp(a, "rd", 2)) {
    unsigned long id = strtoul(a + 2, &e, 10), addr = strtoul(e, &e, 10), len = strtoul(e, NULL, 10);
    int32_t v;
    if (len != 1 && len != 2 && len != 4) { say("usage: ~x rd <id> <addr> <len 1|2|4>\r\n"); return; }
    r = rd((uint8_t)id, (uint16_t)addr, (uint16_t)len, &v, &err);
    if (r == 0) say("%ld\r\n", (long)v); else report(r, err);
  } else if (!strncmp(a, "wr", 2)) {
    unsigned long id = strtoul(a + 2, &e, 10), addr = strtoul(e, &e, 10), len = strtoul(e, &e, 10); long v = strtol(e, NULL, 10);
    if (len != 1 && len != 2 && len != 4) { say("usage: ~x wr <id> <addr> <len 1|2|4> <value>\r\n"); return; }
    r = wr((uint8_t)id, (uint16_t)addr, (uint16_t)len, v, &err); report(r, err);
  } else if (a[0] == 'r' && (a[1] == ' ' || (a[1] >= '0' && a[1] <= '9'))) {
    unsigned long id = strtoul(a + 1, NULL, 10);
    int32_t pos, load, volt, temp, model;
    if ((r = rd((uint8_t)id, A_POS, 4, &pos, &err)) || (r = rd((uint8_t)id, A_LOAD, 2, &load, &err)) ||
        (r = rd((uint8_t)id, A_VOLT, 2, &volt, &err)) || (r = rd((uint8_t)id, A_TEMP, 1, &temp, &err)) ||
        (r = rd((uint8_t)id, A_MODEL, 2, &model, &err))) { report(r, err); return; }
    long deg10 = ((long)pos - 2048) * 3600 / 4096;
    say("ID %lu (model %ld): position %ld (%s%ld.%ld deg from centre), load %ld, %ld.%ld V, %ld C\r\n", id, (long)model, (long)pos,
        deg10 < 0 ? "-" : "", labs(deg10) / 10, labs(deg10) % 10, (long)load, (long)volt / 10, (long)volt % 10, (long)temp);
  } else say("unknown; ~x for the list\r\n");
}
