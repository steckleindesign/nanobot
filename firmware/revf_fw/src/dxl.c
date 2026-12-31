/* Dynamixel X330 servos (Protocol 2.0) on the rev F board's two buses.
 *   bus A = USART2 (PA2 TX, PA3 RX, PA1 driver enable) -> J11 front left, J12 front right   (servo IDs 11-13, 21-23)
 *   bus B = USART3 (PB10 TX, PB11 RX, PB14 driver enable) -> J13 rear left, J14 rear right  (servo IDs 31-33, 41-43)
 * Each bus goes through a 74LVC2G241: driver enable high = the board talks, low = it listens. The UART raises the pin by itself.
 * A request with an ID outside 11-43 (a new servo is ID 1) is tried on whichever bus was chosen with "~x bus a|b".
 * Written 2026-12-26 from the rev D bench driver; NOT YET RUN AGAINST HARDWARE.
 *
 *   ~x                 help                                       ~x bus a|b     bus for IDs that are not 11-43
 *   ~x scan            ping IDs 0-50 on both buses                ~x baud <n>    board's bus speed (servos start at 57600)
 *   ~x id <old> <new>  give a servo a new ID (only ONE unnamed servo on the bus at a time: they all start as ID 1)
 *   ~x on <id> / ~x off <id>   torque on / off                    ~x g <id> <pos>   goal position, 0-4095 (2048 = centre)
 *   ~x r <id>          position, current, temperature, supply voltage
 *   ~x rd <id> <addr> <len>   and   ~x wr <id> <addr> <len> <value>   raw control-table access (len 1, 2 or 4)
 */
#include "board.h"
#include "dxlproto.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static USART_TypeDef *const BUS[2] = { USART2, USART3 };
static uint32_t baud = 57600;
static uint8_t  pick;                                  /* bus for IDs outside the leg numbering */

static void say(const char *fmt, ...)
{
  char b[200]; va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  if (n > (int)sizeof b - 1) n = sizeof b - 1;
  if (n > 0) con_write(b, (uint32_t)n);
}
static USART_TypeDef *bus_of(uint8_t id) { uint8_t leg = id / 10, j = id % 10; return (leg >= 1 && leg <= 4 && j >= 1 && j <= 3) ? BUS[leg > 2] : BUS[pick]; }

static void set_baud(void)
{
  for (int k = 0; k < 2; k++)
  {
    USART_TypeDef *u = BUS[k];
    u->CR1 = 0; u->CR2 = 0;
    u->CR3 = USART_CR3_DEM;                            /* driver-enable pin handled by the UART, active high */
    u->BRR = (HAL_RCC_GetPCLK1Freq() + baud / 2) / baud;
    u->CR1 = (8UL << USART_CR1_DEAT_Pos) | (8UL << USART_CR1_DEDT_Pos) | USART_CR1_UE | USART_CR1_TE;   /* enable half a bit before and after */
  }
}
void dxl_init(void)
{
  GPIO_InitTypeDef g = { 0 };
  __HAL_RCC_GPIOA_CLK_ENABLE(); __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE(); __HAL_RCC_USART3_CLK_ENABLE();
  g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_NOPULL; g.Speed = GPIO_SPEED_FREQ_HIGH; g.Alternate = GPIO_AF7_USART2;
  g.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3; HAL_GPIO_Init(GPIOA, &g);
  g.Pin = GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_14; g.Alternate = GPIO_AF7_USART3; HAL_GPIO_Init(GPIOB, &g);
  set_baud();
}

static uint32_t us_now(void)
{
  uint32_t ms, v;
  do { ms = HAL_GetTick(); v = SysTick->VAL; } while (ms != HAL_GetTick());
  return ms * 1000U + (SysTick->LOAD - v) / ((SysTick->LOAD + 1) / 1000U);
}
static int send(USART_TypeDef *u, const uint8_t *tx, uint32_t n)
{
  u->CR1 &= ~USART_CR1_RE;
  for (uint32_t i = 0; i < n; i++)
  {
    uint32_t t0 = HAL_GetTick();
    while (!(u->ISR & USART_ISR_TXE)) if (HAL_GetTick() - t0 > 5) return -1;
    u->TDR = tx[i];
  }
  uint32_t t0 = HAL_GetTick();
  while (!(u->ISR & USART_ISR_TC)) if (HAL_GetTick() - t0 > 5) return -1;
  return 0;
}
/* One request and its reply: number of reply parameter bytes, or -1 no reply, -2 damaged reply, -3 the servo reported an error. */
static int transact(uint8_t id, uint8_t inst, const uint8_t *par, uint16_t npar, uint8_t *out, uint16_t maxout, uint8_t *err)
{
  uint8_t tx[40], rx[40], e = 0; USART_TypeDef *u = bus_of(id);
  if (npar > 16) return -2;
  if (send(u, tx, dxl_build(tx, id, inst, par, npar))) return -1;
  u->RQR = USART_RQR_RXFRQ;
  u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  u->CR1 |= USART_CR1_RE;
  uint32_t n = 0, need = 11, start = us_now(), byte_us = 12000000U / baud, limit = 3000 + 20 * byte_us;
  while (n < need && (uint32_t)(us_now() - start) < limit)
  {
    if (u->ISR & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) u->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    if (!(u->ISR & USART_ISR_RXNE)) continue;
    uint8_t b = (uint8_t)u->RDR;
    static const uint8_t hdr[4] = { 0xFF, 0xFF, 0xFD, 0x00 };
    if (n < 4 && b != hdr[n]) { n = (b == 0xFF) ? 1 : 0; continue; }
    rx[n++] = b;
    if (n == 7)
    {
      uint32_t l = rx[5] | ((uint32_t)rx[6] << 8);
      if (l < 4 || l + 7 > sizeof rx) { u->CR1 &= ~USART_CR1_RE; return -2; }
      need = l + 7; limit += (need - 11) * byte_us;
    }
  }
  u->CR1 &= ~USART_CR1_RE;
  if (n == 0) return -1;
  if (n < need) return -2;
  int r = dxl_parse(rx, need, id, out, maxout, &e);
  if (err) *err = e;
  return r == -1 ? -2 : r;
}
static int rd(uint8_t id, uint16_t addr, uint16_t len, int32_t *val, uint8_t *err)
{
  uint8_t p[4] = { (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)len, (uint8_t)(len >> 8) }, o[4] = { 0 };
  int r = transact(id, DXL_READ, p, 4, o, 4, err);
  if (r < 0) return r;
  if (r != (int)len) return -2;
  uint32_t v = o[0] | ((uint32_t)o[1] << 8) | ((uint32_t)o[2] << 16) | ((uint32_t)o[3] << 24);
  *val = (len == 1) ? (int32_t)(uint8_t)v : (len == 2) ? (int32_t)(int16_t)v : (int32_t)v;
  return 0;
}
static int wr(uint8_t id, uint16_t addr, uint16_t len, int32_t val, uint8_t *err)
{
  uint8_t p[6] = { (uint8_t)addr, (uint8_t)(addr >> 8), (uint8_t)val, (uint8_t)(val >> 8), (uint8_t)(val >> 16), (uint8_t)(val >> 24) };
  int r = transact(id, DXL_WRITE, p, (uint16_t)(2 + len), NULL, 0, err);
  return r < 0 ? r : 0;
}

/* for the walking code (inc/hw.h) */
int dxl_ping(uint8_t id, uint16_t *model) { uint8_t o[3]; int r = transact(id, DXL_PING, NULL, 0, o, 3, NULL); if (r < 2) return 1; *model = (uint16_t)(o[0] | o[1] << 8); return 0; }
int dxl_read(uint8_t id, uint16_t addr, uint8_t len, int32_t *val) { return rd(id, addr, len, val, NULL) || 0; }
int dxl_write(uint8_t id, uint16_t addr, uint8_t len, int32_t val) { return wr(id, addr, len, val, NULL) != 0; }
/* Goal positions as one "sync write" per bus; no servo answers. Both buses are sent at the same time (about 8 ms for 12 servos at 57600). */
void dxl_goal(const uint8_t *id, const int32_t *pos, uint8_t n)
{
  static uint8_t pk[2][8 + 4 + 6 * 6 + 2 + 4]; uint8_t par[4 + 6 * 5]; uint32_t len[2] = { 0, 0 }, at[2] = { 0, 0 };
  for (int b = 0; b < 2; b++)
  {
    uint32_t k = 4; par[0] = 116; par[1] = 0; par[2] = 4; par[3] = 0;
    for (uint8_t i = 0; i < n && k + 5 <= sizeof par; i++) if (bus_of(id[i]) == BUS[b])
    { par[k++] = id[i]; par[k++] = (uint8_t)pos[i]; par[k++] = (uint8_t)(pos[i] >> 8); par[k++] = (uint8_t)(pos[i] >> 16); par[k++] = (uint8_t)(pos[i] >> 24); }
    if (k > 4) len[b] = dxl_build(pk[b], DXL_ALL, DXL_SYNC_WRITE, par, k);
    BUS[b]->CR1 &= ~USART_CR1_RE;
  }
  uint32_t t0 = HAL_GetTick();
  while ((at[0] < len[0] || at[1] < len[1]) && HAL_GetTick() - t0 < 40)
    for (int b = 0; b < 2; b++) if (at[b] < len[b] && (BUS[b]->ISR & USART_ISR_TXE)) BUS[b]->TDR = pk[b][at[b]++];
  while (!((BUS[0]->ISR & USART_ISR_TC) && (BUS[1]->ISR & USART_ISR_TC)) && HAL_GetTick() - t0 < 45) { }
}

static void report(int r, uint8_t err)
{
  if (r == -1)      say("no reply (leg power on? ~p shows it. Then the plug, the ID, ~x bus and ~x baud)\r\n");
  else if (r == -2) say("damaged reply (wrong baud, or two servos with the same ID answering at once)\r\n");
  else if (r == -3) say("servo refused: error code 0x%02X%s\r\n", err, (err & 0x7F) == 7 ? " (access: switch torque off first)" : (err & 0x7F) == 4 ? " (value out of range)" : "");
  else              say("ok\r\n");
}

void dxl_cmd(const char *a)
{
  int id, id2, addr, len; long v; uint8_t err = 0; int32_t val; char c;
  while (*a == ' ') a++;
  if (!strcmp(a, "scan"))
  {
    int found = 0; uint8_t keep = pick;
    for (pick = 0; pick < 2; pick++) for (id = 0; id <= 50; id++)
    {
      uint8_t leg = (uint8_t)(id / 10), j = (uint8_t)(id % 10);
      if (leg >= 1 && leg <= 4 && j >= 1 && j <= 3 && (leg > 2) != pick) continue;       /* a leg ID lives on one bus only */
      uint8_t o[3]; int r = transact((uint8_t)id, DXL_PING, NULL, 0, o, 3, &err);
      if (r >= 3) { say("bus %c: ID %d, model %d, firmware %d\r\n", 'A' + pick, id, o[0] | o[1] << 8, o[2]); found++; }
      else if (r == -2) { say("bus %c: ID %d, damaged reply (two servos with this ID?)\r\n", 'A' + pick, id); found++; }
      hw_idle();
    }
    pick = keep;
    if (!found) say("nothing answered on either bus at %lu baud\r\n", (unsigned long)baud);
  }
  else if (sscanf(a, "bus %c", &c) == 1 && (c == 'a' || c == 'b')) { pick = (uint8_t)(c == 'b'); say("IDs outside 11-43 now go to bus %c (J1%d, J1%d)\r\n", 'A' + pick, pick ? 3 : 1, pick ? 4 : 2); }
  else if (sscanf(a, "baud %ld", &v) == 1 && v >= 9600 && v <= 1000000) { baud = (uint32_t)v; set_baud(); say("board's bus speed %lu (the servos' own setting is control-table address 8)\r\n", (unsigned long)baud); }
  else if (sscanf(a, "id %d %d", &id, &id2) == 2 && id >= 0 && id <= 252 && id2 >= 0 && id2 <= 252)
  {
    USART_TypeDef *was = bus_of((uint8_t)id);
    int r = wr((uint8_t)id, 64, 1, 0, &err);                       /* the ID can only change with torque off */
    if (r == 0) r = wr((uint8_t)id, 7, 1, id2, &err);
    report(r, err);
    if (r == 0 && bus_of((uint8_t)id2) != was) say("note: ID %d belongs on bus %c: move the plug\r\n", id2, bus_of((uint8_t)id2) == USART2 ? 'A' : 'B');
  }
  else if (sscanf(a, "on %d", &id) == 1)  report(wr((uint8_t)id, 64, 1, 1, &err), err);
  else if (sscanf(a, "off %d", &id) == 1) report(wr((uint8_t)id, 64, 1, 0, &err), err);
  else if (sscanf(a, "g %d %ld", &id, &v) == 2 && v >= 0 && v <= 4095) report(wr((uint8_t)id, 116, 4, (int32_t)v, &err), err);
  else if (sscanf(a, "rd %d %d %d", &id, &addr, &len) == 3 && (len == 1 || len == 2 || len == 4))
  { int r = rd((uint8_t)id, (uint16_t)addr, (uint16_t)len, &val, &err); if (r) report(r, err); else say("%ld\r\n", (long)val); }
  else if (sscanf(a, "wr %d %d %d %ld", &id, &addr, &len, &v) == 4 && (len == 1 || len == 2 || len == 4)) report(wr((uint8_t)id, (uint16_t)addr, (uint16_t)len, (int32_t)v, &err), err);
  else if (sscanf(a, "r %d", &id) == 1)
  {
    int32_t p, cur, t, mv; int r = rd((uint8_t)id, 132, 4, &p, &err);
    if (r == 0) r = rd((uint8_t)id, 126, 2, &cur, &err);
    if (r == 0) r = rd((uint8_t)id, 146, 1, &t, &err);
    if (r == 0) r = rd((uint8_t)id, 144, 2, &mv, &err);
    if (r) report(r, err); else say("ID %d: position %ld (%ld.%ld deg from centre), current %ld mA, %ld C, %ld.%ld V\r\n", id, (long)p, (long)((p - 2048) * 3600 / 4096 / 10), (long)(labs((p - 2048) * 3600 / 4096) % 10), (long)cur, (long)t, (long)(mv / 10), (long)(mv % 10));
  }
  else say("~x scan | bus a|b | baud <n> | id <old> <new> | on <id> | off <id> | g <id> <0-4095> | r <id> | rd <id> <addr> <len> | wr <id> <addr> <len> <value>\r\n"
           "leg power must be on first: ~leg <1-4> on (or the walking code's \"on\")\r\n");
}
