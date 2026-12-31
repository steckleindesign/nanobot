/* Dynamixel Protocol 2.0 packets (ROBOTIS e-Manual): building, checking, CRC. No hardware in here. */
#include "dxlproto.h"
uint16_t dxl_crc(uint16_t crc, const uint8_t *d, uint32_t n)
{
  while (n--) { crc ^= (uint16_t)(*d++ << 8); for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x8005) : (uint16_t)(crc << 1); }
  return crc;
}
/* -> packet length. Parameters are byte-stuffed (FF FF FD inside them becomes FF FF FD FD). */
uint32_t dxl_build(uint8_t *o, uint8_t id, uint8_t inst, const uint8_t *par, uint32_t np)
{
  uint32_t n = 8;
  o[0] = 0xFF; o[1] = 0xFF; o[2] = 0xFD; o[3] = 0; o[4] = id; o[7] = inst;
  for (uint32_t i = 0; i < np; i++)
  {
    o[n++] = par[i];
    if (i >= 2 && par[i] == 0xFD && par[i - 1] == 0xFF && par[i - 2] == 0xFF) o[n++] = 0xFD;
  }
  uint32_t len = n - 7 + 2;                                  /* instruction + parameters + CRC */
  o[5] = (uint8_t)len; o[6] = (uint8_t)(len >> 8);
  uint16_t c = dxl_crc(0, o, n);
  o[n++] = (uint8_t)c; o[n++] = (uint8_t)(c >> 8);
  return n;
}
/* A complete status packet in b[0..n)? -> number of parameter bytes (copied to par, at most max), or <0: -1 not a packet, -2 bad CRC, -3 servo reported an error (*err) */
int dxl_parse(const uint8_t *b, uint32_t n, uint8_t id, uint8_t *par, uint32_t max, uint8_t *err)
{
  if (n < 11 || b[0] != 0xFF || b[1] != 0xFF || b[2] != 0xFD || b[4] != id || b[7] != 0x55) return -1;
  uint32_t len = b[5] | (uint32_t)b[6] << 8;
  if (len < 4 || n != len + 7) return -1;
  uint16_t c = dxl_crc(0, b, n - 2);
  if (b[n - 2] != (uint8_t)c || b[n - 1] != (uint8_t)(c >> 8)) return -2;
  *err = b[8];
  uint32_t np = 0;
  for (uint32_t i = 9; i < n - 2; i++)
  {
    if (i >= 12 && b[i] == 0xFD && b[i - 1] == 0xFD && b[i - 2] == 0xFF && b[i - 3] == 0xFF) continue;   /* stuffing byte */
    if (np < max) par[np] = b[i];
    np++;
  }
  return (b[8] & 0x7F) ? -3 : (int)np;
}
