#ifndef DXLPROTO_H
#define DXLPROTO_H
#include <stdint.h>
#define DXL_PING 0x01
#define DXL_READ 0x02
#define DXL_WRITE 0x03
#define DXL_REBOOT 0x08
#define DXL_SYNC_WRITE 0x83
#define DXL_ALL 0xFE
uint16_t dxl_crc(uint16_t crc, const uint8_t *d, uint32_t n);
uint32_t dxl_build(uint8_t *o, uint8_t id, uint8_t inst, const uint8_t *par, uint32_t np);
int      dxl_parse(const uint8_t *b, uint32_t n, uint8_t id, uint8_t *par, uint32_t max, uint8_t *err);
#endif
