/* Serial link to the Pi on the 4-pin header J8: a second console beside USB.
 *
 * Wiring (rev D J8: 1 = GND, 2 = +5 V, 3 = TX, 4 = RX; both sides are 3.3 V logic):
 *   J8 pin 3 (PC10, board transmits) -> Pi header pin 10 (GPIO15, RXD)
 *   J8 pin 4 (PC11, board receives)  -> Pi header pin 8  (GPIO14, TXD)
 * USART3, 115200 baud, 8 data bits, no parity, 1 stop bit.
 *
 * The link stays shut until the other side sends the line "@nanobot". Until then nothing received here reaches
 * the console and nothing is sent, so start-up chatter or noise on the wire cannot move the robot. Once open,
 * every received character is handled exactly like one typed over USB, and everything printed to USB is
 * copied to the link. It stays open until the board resets. "@bye" on a line of its own shuts it again.
 *
 * The Dynamixel bench driver (dxl.c, ~x) uses the same pins; its first use calls link_stop().
 *
 * Written 2026-12-12; NOT YET RUN AGAINST HARDWARE.
 *
 * Rev E with the sensor deck (builds with -DLINK_REPLY_ON_LIDAR_PIN, i.e. make ROBOT=reve), added 2026-12-17:
 * the deck wires the Pi's TXD to PC11 as above, but the Pi's RXD is wired to the lidar's data line (deck JP1),
 * not to PC10. That same line also reaches the MCU on PA10 (USART1_RX, ribbon pin 1). So in this build the
 * board receives on USART3 as before and SENDS on PA10, using USART1 with its two pins swapped. PA10 is left
 * as an input until "@nanobot" opens the link and goes back to an input on "@bye".
 * THIS ONLY WORKS WITH NO LIDAR PLUGGED INTO DECK J3: a lidar drives the same line. Before a lidar goes on, the
 * replies have to move (deck J6 pin 15 = PC10, or SPI) and this build option has to go.
 */
#include "board.h"
#include <string.h>

#define LINK_BAUD 115200U
#define RX_N 256U
#define TX_N 2048U

static volatile uint8_t  rx_ring[RX_N], tx_ring[TX_N];
static volatile uint16_t rx_w, rx_r, tx_w, tx_r;
static volatile uint8_t  up, is_open, greet, hold;
static volatile uint32_t n_rx, n_err, n_lost;
static char    word[10];          /* the line being received while shut, or a possible "@bye" while open */
static uint8_t word_n, word_bad;

#ifdef LINK_REPLY_ON_LIDAR_PIN
#define TXU USART1                /* the USART that sends: USART1 with TX and RX swapped, on PA10 */
static void reply_pin(uint8_t on)
{
  GPIO_InitTypeDef g = { 0 };
  g.Pin = GPIO_PIN_10; g.Pull = GPIO_PULLUP; g.Speed = GPIO_SPEED_FREQ_LOW;
  if (on)
  {
    USART1->CR1 = 0;
    USART1->CR2 = USART_CR2_SWAP;                 /* must be set while the USART is off */
    USART1->CR3 = 0;
    USART1->BRR = (HAL_RCC_GetPCLK2Freq() + LINK_BAUD / 2U) / LINK_BAUD;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE;
    g.Mode = GPIO_MODE_AF_PP; g.Alternate = GPIO_AF7_USART1;
  }
  else
  {
    USART1->CR1 = 0;
    g.Mode = GPIO_MODE_INPUT;
  }
  HAL_GPIO_Init(GPIOA, &g);
}
#else
#define TXU USART3
static void reply_pin(uint8_t on) { (void)on; }
#endif

void link_init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_USART3_CLK_ENABLE();
  GPIO_InitTypeDef g = { 0 };
  g.Pin = GPIO_PIN_10 | GPIO_PIN_11; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;   /* pull-up: an unconnected RX reads idle */
  g.Speed = GPIO_SPEED_FREQ_LOW; g.Alternate = GPIO_AF7_USART3;
  HAL_GPIO_Init(GPIOC, &g);
  USART3->CR1 = 0;
  USART3->CR2 = 0;
  USART3->CR3 = 0;
  USART3->BRR = (HAL_RCC_GetPCLK1Freq() + LINK_BAUD / 2U) / LINK_BAUD;
  USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
  rx_w = rx_r = tx_w = tx_r = 0;
  is_open = greet = hold = 0; word_n = word_bad = 0;
#ifdef LINK_REPLY_ON_LIDAR_PIN
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();
  reply_pin(0);
  HAL_NVIC_SetPriority(USART1_IRQn, 3, 0);        /* same priority as USART3: the two handlers never interrupt each other */
  HAL_NVIC_EnableIRQ(USART1_IRQn);
#endif
  HAL_NVIC_SetPriority(USART3_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(USART3_IRQn);
  up = 1;
}

/* Hand the pins to another user (the Dynamixel driver). */
void link_stop(void)
{
  HAL_NVIC_DisableIRQ(USART3_IRQn);
  USART3->CR1 = 0;
  up = is_open = 0;
  reply_pin(0);
}

static void rx_push(uint8_t b)
{
  uint16_t nx = (uint16_t)((rx_w + 1U) % RX_N);
  if (nx == rx_r) { n_lost++; return; }
  rx_ring[rx_w] = b; rx_w = nx;
}

/* One received byte. While shut: collect a line and open on "@nanobot". While open: pass everything on, and
 * shut again on a line that is exactly "@bye" (its characters are held back until the line is known). */
static void rx_byte(uint8_t b)
{
  uint8_t eol = (b == '\r' || b == '\n');
  if (!is_open)
  {
    if (eol)
    {
      if (!word_bad && word_n == 8 && !memcmp(word, "@nanobot", 8)) { reply_pin(1); is_open = 1; greet = 1; }
      word_n = word_bad = 0;
    }
    else if (word_n < sizeof word) word[word_n++] = (char)b;
    else word_bad = 1;
    return;
  }
  if (word_n == 0 && !word_bad && b != '@') { if (!eol) word_bad = 1; rx_push(b); if (eol) word_bad = 0; return; }
  if (word_bad) { rx_push(b); if (eol) word_bad = 0; return; }
  /* inside a line that began with '@' */
  if (eol)
  {
#ifdef LINK_REPLY_ON_LIDAR_PIN
    if (word_n == 4 && !memcmp(word, "@bye", 4)) { is_open = 0; tx_r = tx_w; reply_pin(0); }   /* drop what is queued: the pin stops sending now */
#else
    if (word_n == 4 && !memcmp(word, "@bye", 4)) is_open = 0;
#endif
    else { for (uint8_t i = 0; i < word_n; i++) rx_push((uint8_t)word[i]); rx_push(b); }
    word_n = 0;
    return;
  }
  word[word_n++] = (char)b;
  if (word_n > 4 || memcmp(word, "@bye", word_n))
  {                                             /* not "@bye" after all: release what was held back */
    for (uint8_t i = 0; i < word_n; i++) rx_push((uint8_t)word[i]);
    word_n = 0; word_bad = 1;
  }
}

void USART3_IRQHandler(void)
{
  uint32_t isr = USART3->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
  {
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    n_err++;
    if (isr & (USART_ISR_FE | USART_ISR_NE)) { if (isr & USART_ISR_RXNE) (void)USART3->RDR; isr &= ~USART_ISR_RXNE; }
  }
  if (isr & USART_ISR_RXNE) { uint8_t b = (uint8_t)USART3->RDR; n_rx++; rx_byte(b); }
#ifndef LINK_REPLY_ON_LIDAR_PIN
  if ((USART3->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE))
  {
    if (tx_r != tx_w) { USART3->TDR = tx_ring[tx_r]; tx_r = (uint16_t)((tx_r + 1U) % TX_N); }
    else USART3->CR1 &= ~USART_CR1_TXEIE;
  }
#endif
}

#ifdef LINK_REPLY_ON_LIDAR_PIN
void USART1_IRQHandler(void)
{
  if ((USART1->CR1 & USART_CR1_TXEIE) && (USART1->ISR & USART_ISR_TXE))
  {
    if (tx_r != tx_w) { USART1->TDR = tx_ring[tx_r]; tx_r = (uint16_t)((tx_r + 1U) % TX_N); }
    else USART1->CR1 &= ~USART_CR1_TXEIE;
  }
}
#endif

/* Queue text for the link. Never blocks: what does not fit is dropped and counted. */
void link_write(const char *s, uint32_t n)
{
  if (!up || !is_open || hold) return;
  while (n--)
  {
    uint16_t nx = (uint16_t)((tx_w + 1U) % TX_N);
    if (nx == tx_r) { n_lost += n + 1U; break; }
    tx_ring[tx_w] = (uint8_t)*s++;
    tx_w = nx;
  }
  TXU->CR1 |= USART_CR1_TXEIE;
}

/* Next character received over the link, or -1. */
int link_getc(void)
{
  if (!up) return -1;
  if (greet) { greet = 0; link_write("link open\r\n", 11); }
  if (rx_r == rx_w) return -1;
  int c = rx_ring[rx_r];
  rx_r = (uint16_t)((rx_r + 1U) % RX_N);
  return c;
}

/* 1 = do not copy USB output to the link (used around binary thermal frames). */
void link_hold(uint8_t on) { hold = on; }

/* state: 0 = off (pins in use elsewhere), 1 = waiting for "@nanobot", 2 = open */
uint8_t link_state(uint32_t *rx, uint32_t *err, uint32_t *lost)
{
  if (rx) *rx = n_rx;
  if (err) *err = n_err;
  if (lost) *lost = n_lost;
  return !up ? 0 : (is_open ? 2 : 1);
}
