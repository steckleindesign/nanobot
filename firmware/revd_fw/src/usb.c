/* USB virtual serial port (CDC) for the rev D console: glue between ST's USB
 * device library and the G474's full-speed USB peripheral. Clock: HSI48, trimmed
 * against the host's 1 ms frames (CRS), so no crystal is needed. */
#include "board.h"
#include "usbd_core.h"
#include "usbd_cdc.h"

static PCD_HandleTypeDef  hpcd;
static USBD_HandleTypeDef husb;

/* ---- descriptors ---- */
static uint8_t dev_desc[18] = {
  18, USB_DESC_TYPE_DEVICE, 0x00, 0x02, 0x02, 0x02, 0x00, USB_MAX_EP0_SIZE,
  0x83, 0x04, 0x40, 0x57,            /* 0483:5740, ST virtual COM port */
  0x00, 0x02, 1, 2, 3, 1 };
static uint8_t lang_desc[4] = { 4, USB_DESC_TYPE_STRING, 0x09, 0x04 };
static uint8_t str_buf[USBD_MAX_STR_DESC_SIZ];

static uint8_t *d_device(USBD_SpeedTypeDef s, uint16_t *len) { (void)s; *len = sizeof dev_desc; return dev_desc; }
static uint8_t *d_lang(USBD_SpeedTypeDef s, uint16_t *len)   { (void)s; *len = sizeof lang_desc; return lang_desc; }
static uint8_t *d_str(const char *t, uint16_t *len) { USBD_GetString((uint8_t *)t, str_buf, len); return str_buf; }
static uint8_t *d_mfr(USBD_SpeedTypeDef s, uint16_t *len)    { (void)s; return d_str("nanobot", len); }
static uint8_t *d_prod(USBD_SpeedTypeDef s, uint16_t *len)   { (void)s; return d_str("nanobot rev D console", len); }
static uint8_t *d_cfg(USBD_SpeedTypeDef s, uint16_t *len)    { (void)s; return d_str("CDC", len); }
static uint8_t *d_serial(USBD_SpeedTypeDef s, uint16_t *len)
{
  static const char hex[] = "0123456789ABCDEF";
  char t[13];
  uint32_t a = *(uint32_t *)UID_BASE + *(uint32_t *)(UID_BASE + 8), b = *(uint32_t *)(UID_BASE + 4);
  (void)s;
  for (int i = 0; i < 8; i++) t[i]     = hex[(a >> (28 - 4 * i)) & 15];
  for (int i = 0; i < 4; i++) t[8 + i] = hex[(b >> (28 - 4 * i)) & 15];
  t[12] = 0;
  return d_str(t, len);
}
static USBD_DescriptorsTypeDef desc = { d_device, d_lang, d_mfr, d_prod, d_serial, d_cfg, d_cfg };

/* ---- CDC interface: received bytes go into a ring, transmit is blocking with a short timeout ---- */
static uint8_t  rx_pkt[CDC_DATA_FS_MAX_PACKET_SIZE];
/* Nothing here blocks. Received bytes wait in rx_ring; when it is nearly full the
 * next packet is simply not asked for, so the laptop holds its data back and no
 * character is ever dropped. Output waits in tx_ring and goes out from usb_poll()
 * a packet at a time; if nobody is reading it, the oldest unsent output is kept
 * and new output is dropped. */
#define RX_N 1024U
#define TX_N 2048U
static uint8_t  rx_ring[RX_N];
static volatile uint16_t rx_w, rx_r;
static volatile uint8_t  rx_paused;
static uint8_t  tx_ring[TX_N];
static uint16_t tx_w, tx_r;
static uint8_t  tx_buf[255];
static uint8_t  line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0, 0, 8 };   /* 115200 8N1, cosmetic */

static int8_t c_init(void)   { USBD_CDC_SetRxBuffer(&husb, rx_pkt); return USBD_OK; }
static int8_t c_deinit(void) { return USBD_OK; }
static int8_t c_control(uint8_t cmd, uint8_t *p, uint16_t n)
{
  (void)n;
  if (cmd == CDC_SET_LINE_CODING) memcpy(line_coding, p, 7);
  if (cmd == CDC_GET_LINE_CODING) memcpy(p, line_coding, 7);
  return USBD_OK;
}
static uint32_t rx_free(void) { return (uint32_t)((rx_r + RX_N - rx_w - 1U) % RX_N); }

static int8_t c_receive(uint8_t *buf, uint32_t *len)
{
  for (uint32_t i = 0; i < *len; i++)
  {
    uint16_t nx = (uint16_t)((rx_w + 1U) % RX_N);
    if (nx != rx_r) { rx_ring[rx_w] = buf[i]; rx_w = nx; }
  }
  if (rx_free() >= CDC_DATA_FS_MAX_PACKET_SIZE) USBD_CDC_ReceivePacket(&husb);
  else rx_paused = 1;                       /* usb_poll() asks again once there is room */
  return USBD_OK;
}
static int8_t c_txdone(uint8_t *b, uint32_t *l, uint8_t ep) { (void)b; (void)l; (void)ep; return USBD_OK; }
static USBD_CDC_ItfTypeDef cdc_if = { c_init, c_deinit, c_control, c_receive, c_txdone };

int usb_getc(void)
{
  if (rx_r == rx_w) return -1;
  int c = rx_ring[rx_r];
  rx_r = (uint16_t)((rx_r + 1U) % RX_N);
  return c;
}

static uint8_t tx_busy(void)
{
  USBD_CDC_HandleTypeDef *h = (USBD_CDC_HandleTypeDef *)husb.pClassData;
  return (husb.dev_state != USBD_STATE_CONFIGURED) || (h == NULL) || (h->TxState != 0U);
}

void usb_poll(void);

uint32_t usb_tx_free(void) { return (uint32_t)((tx_r + TX_N - tx_w - 1U) % TX_N); }

void usb_write(const char *s, uint32_t n)
{
  static uint8_t stuck = 0;                 /* the queue filled and did not drain: nobody is reading */
  link_write(s, n);                         /* the Pi's serial link gets a copy of everything printed */
  while (n--)
  {
    uint16_t nx = (uint16_t)((tx_w + 1U) % TX_N);
    if (nx == tx_r)
    {                                       /* full: give a listening terminal 30 ms to take some */
      uint32_t t0 = HAL_GetTick();
      while (!stuck && nx == tx_r && (HAL_GetTick() - t0) < 30U) usb_poll();
      if (nx == tx_r) { stuck = 1; return; }
    }
    stuck = 0;
    tx_ring[tx_w] = (uint8_t)*s++;
    tx_w = nx;
  }
}

/* Call often from the main loop. */
void usb_poll(void)
{
  if (rx_paused && rx_free() >= CDC_DATA_FS_MAX_PACKET_SIZE) { rx_paused = 0; USBD_CDC_ReceivePacket(&husb); }
  if (tx_r == tx_w || tx_busy()) return;
  uint32_t k = 0;
  while (tx_r != tx_w && k < sizeof tx_buf) { tx_buf[k++] = tx_ring[tx_r]; tx_r = (uint16_t)((tx_r + 1U) % TX_N); }
  if (k % CDC_DATA_FS_MAX_PACKET_SIZE == 0U) { k--; tx_r = (uint16_t)((tx_r + TX_N - 1U) % TX_N); }   /* never end on a full packet */
  USBD_CDC_SetTxBuffer(&husb, tx_buf, (uint16_t)k);
  USBD_CDC_TransmitPacket(&husb);
}

void usb_init(void)
{
  USBD_Init(&husb, &desc, 0);
  USBD_RegisterClass(&husb, &USBD_CDC);
  USBD_CDC_RegisterInterface(&husb, &cdc_if);
  USBD_Start(&husb);
}

void usb_stop(void) { USBD_Stop(&husb); }

/* ---- low-level glue ---- */
void USB_LP_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd); }

void HAL_PCD_MspInit(PCD_HandleTypeDef *h)
{
  RCC_PeriphCLKInitTypeDef p = { 0 };
  RCC_CRSInitTypeDef c = { 0 };
  (void)h;
  p.PeriphClockSelection = RCC_PERIPHCLK_USB;
  p.UsbClockSelection    = RCC_USBCLKSOURCE_HSI48;
  HAL_RCCEx_PeriphCLKConfig(&p);
  __HAL_RCC_CRS_CLK_ENABLE();
  c.Prescaler             = RCC_CRS_SYNC_DIV1;
  c.Source                = RCC_CRS_SYNC_SOURCE_USB;
  c.Polarity              = RCC_CRS_SYNC_POLARITY_RISING;
  c.ReloadValue           = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
  c.ErrorLimitValue       = RCC_CRS_ERRORLIMIT_DEFAULT;
  c.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&c);
  __HAL_RCC_USB_CLK_ENABLE();
  HAL_NVIC_SetPriority(USB_LP_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(USB_LP_IRQn);
}

void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *h) { USBD_LL_SetupStage(h->pData, (uint8_t *)h->Setup); }
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *h, uint8_t ep) { USBD_LL_DataOutStage(h->pData, ep, h->OUT_ep[ep].xfer_buff); }
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *h, uint8_t ep)  { USBD_LL_DataInStage(h->pData, ep, h->IN_ep[ep].xfer_buff); }
void HAL_PCD_SOFCallback(PCD_HandleTypeDef *h)     { USBD_LL_SOF(h->pData); }
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *h)   { USBD_LL_SetSpeed(h->pData, USBD_SPEED_FULL); USBD_LL_Reset(h->pData); }
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *h) { USBD_LL_Suspend(h->pData); }
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *h)  { USBD_LL_Resume(h->pData); }

static USBD_StatusTypeDef st(HAL_StatusTypeDef s) { return (s == HAL_OK) ? USBD_OK : ((s == HAL_BUSY) ? USBD_BUSY : USBD_FAIL); }

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
  hpcd.pData = pdev;
  pdev->pData = &hpcd;
  hpcd.Instance = USB;
  hpcd.Init.dev_endpoints = 8;
  hpcd.Init.speed = PCD_SPEED_FULL;
  hpcd.Init.phy_itface = PCD_PHY_EMBEDDED;
  hpcd.Init.Sof_enable = DISABLE;
  hpcd.Init.low_power_enable = DISABLE;
  hpcd.Init.lpm_enable = DISABLE;
  hpcd.Init.battery_charging_enable = DISABLE;
  if (HAL_PCD_Init(&hpcd) != HAL_OK) return USBD_FAIL;
  HAL_PCDEx_PMAConfig(&hpcd, 0x00, PCD_SNG_BUF, 0x18);
  HAL_PCDEx_PMAConfig(&hpcd, 0x80, PCD_SNG_BUF, 0x58);
  HAL_PCDEx_PMAConfig(&hpcd, CDC_IN_EP,  PCD_SNG_BUF, 0xC0);
  HAL_PCDEx_PMAConfig(&hpcd, CDC_OUT_EP, PCD_SNG_BUF, 0x110);
  HAL_PCDEx_PMAConfig(&hpcd, CDC_CMD_EP, PCD_SNG_BUF, 0x100);
  return USBD_OK;
}
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *p) { return st(HAL_PCD_DeInit(p->pData)); }
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *p)  { return st(HAL_PCD_Start(p->pData)); }
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *p)   { return st(HAL_PCD_Stop(p->pData)); }
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *p, uint8_t ep, uint8_t type, uint16_t mps) { return st(HAL_PCD_EP_Open(p->pData, ep, mps, type)); }
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *p, uint8_t ep) { return st(HAL_PCD_EP_Close(p->pData, ep)); }
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *p, uint8_t ep) { return st(HAL_PCD_EP_Flush(p->pData, ep)); }
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *p, uint8_t ep) { return st(HAL_PCD_EP_SetStall(p->pData, ep)); }
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *p, uint8_t ep) { return st(HAL_PCD_EP_ClrStall(p->pData, ep)); }
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *p, uint8_t ep)
{
  PCD_HandleTypeDef *h = p->pData;
  return (ep & 0x80U) ? h->IN_ep[ep & 0x7FU].is_stall : h->OUT_ep[ep & 0x7FU].is_stall;
}
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *p, uint8_t a) { return st(HAL_PCD_SetAddress(p->pData, a)); }
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *p, uint8_t ep, uint8_t *b, uint32_t n) { return st(HAL_PCD_EP_Transmit(p->pData, ep, b, n)); }
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *p, uint8_t ep, uint8_t *b, uint32_t n) { return st(HAL_PCD_EP_Receive(p->pData, ep, b, n)); }
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *p, uint8_t ep) { return HAL_PCD_EP_GetRxCount(p->pData, ep); }
USBD_StatusTypeDef USBD_LL_SetTestMode(USBD_HandleTypeDef *p, uint8_t m) { (void)p; (void)m; return USBD_OK; }
void USBD_LL_Delay(uint32_t ms) { HAL_Delay(ms); }
void *USBD_static_malloc(uint32_t size)
{
  static uint32_t mem[(sizeof(USBD_CDC_HandleTypeDef) / 4U) + 1U];
  (void)size;
  return mem;
}
void USBD_static_free(void *p) { (void)p; }
