#ifndef OD_H
#define OD_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define OD_CONTROL 0x2002u

enum { OD_STATUS = 0x2100, OD_ZERO, OD_CALIB, OD_IDENT, OD_SAVE, OD_PHASE,
       OD_APPLY_MOTOR, OD_RETRY_ENCODER = 0x2108 };

#define ATTR_R      0x01
#define ATTR_W      0x02
#define ATTR_RW     0x03
#define ATTR_ROM    0x04
#define ATTR_RAM    0x08

#define ATTR_SAVE   0x10  // RAM 操作也需要等存储结果

typedef struct {
    uint16_t index;
    void *obj;
    uint8_t datasize;
    uint8_t attribute;
    bool (*update_func)(uint8_t *data);
} OD_entry_t;

extern const OD_entry_t ODList[];
extern const size_t ODObjsCount;

bool OD_store(const OD_entry_t *entry, const uint8_t *data);
bool OD_wait_save(uint16_t index);
uint8_t OD_read(uint16_t idx, uint8_t *data);
uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size);

#endif
