#ifndef OD_H
#define OD_H

#include <stdint.h>

#define ATTR_R      0x01
#define ATTR_W      0x02
#define ATTR_RW     0x03
#define ATTR_ROM    0x04
#define ATTR_RAM    0x08

uint8_t OD_read(uint16_t idx, uint8_t *data);
uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size);

#endif
