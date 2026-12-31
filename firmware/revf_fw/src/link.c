/* Serial link to the Pi Zero 2 W plugged onto the board: a second console beside USB.
 * UART4, 115200 8N1: PC10 (board transmits) -> Pi header pin 10 (RXD), PC11 (board receives) <- Pi pin 8 (TXD), 330R in each line.
 * The link stays shut until the Pi sends the line "@nanobot"; "@bye" shuts it again. While open, every received character is
 * handled like one typed over USB and everything printed to USB is copied to the Pi.
 * Taken from the rev D firmware (where it runs on USART3). NOT YET RUN ON A REV F BOARD. */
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

#define TXU UART4
static void reply_pin(uint8_t on) { (void)on; }

void link_init(void)
{
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_UART4_CLK_ENABLE();
  GPIO_InitTypeDef g = { 0 };
  g.Pin = GPIO_PIN_10 | GPIO_PIN_11; g.Mode = GPIO_MODE_AF_PP; g.Pull = GPIO_PULLUP;   /* pull-up: an unconnected RX reads idle */
  g.Speed = GPIO_SPEED_FREQ_LOW; g.Alternate = GPIO_AF5_UART4;
  HAL_GPIO_Init(GPIOC, &g);
  UART4->CR1 = 0;
  UART4->CR2 = 0;
  UART4->CR3 = 0;
  UART4->BRR = (HAL_RCC_GetPCLK1Freq() + LINK_BAUD / 2U) / LINK_BAUD;
  UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
  UART4->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
  rx_w = rx_r = tx_w = tx_r = 0;
  is_open = greet = hold = 0; word_n = word_bad = 0;
  HAL_NVIC_SetPriority(UART4_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(UART4_IRQn);
  up = 1;
}

/* Hand the pins to another user (the Dynamixel driver). */
void link_stop(void)
{
  HAL_NVIC_DisableIRQ(UART4_IRQn);
  UART4->CR1 = 0;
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
    if (word_n == 4 && !memcmp(word, "@bye", 4)) is_open = 0;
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

void UART4_IRQHandler(void)
{
  uint32_t isr = UART4->ISR;
  if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE))
  {
    UART4->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    n_err++;
    if (isr & (USART_ISR_FE | USART_ISR_NE)) { if (isr & USART_ISR_RXNE) (void)UART4->RDR; isr &= ~USART_ISR_RXNE; }
  }
  if (isr & USART_ISR_RXNE) { uint8_t b = (uint8_t)UART4->RDR; n_rx++; rx_byte(b); }
  if ((UART4->CR1 & USART_CR1_TXEIE) && (isr & USART_ISR_TXE))
  {
    if (tx_r != tx_w) { UART4->TDR = tx_ring[tx_r]; tx_r = (uint16_t)((tx_r + 1U) % TX_N); }
    else UART4->CR1 &= ~USART_CR1_TXEIE;
  }
}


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
