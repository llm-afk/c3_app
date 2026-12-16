#include "od.h"
#include "com_can.h"
#include "task.h"
#include <string.h>

static const OD_entry_t *find_entry(uint16_t index)
{
    size_t lo = 0, hi = ODObjsCount;
    while (lo < hi) {
        const size_t mid = lo + (hi - lo) / 2;
        const OD_entry_t *entry = &ODList[mid];
        if (entry->index == index) return entry;
        if (entry->index < index) lo = mid + 1;
        else hi = mid;
    }
    return NULL;
}

uint8_t OD_read(uint16_t idx, uint8_t *data)
{
    const OD_entry_t *entry = find_entry(idx);
    memset(data, 0, 4);
    if (!entry || !(entry->attribute & ATTR_R)) return CS_ERR;

    static const uint8_t ack[] = {CS_ERR, CS_R_ACK_1, CS_R_ACK_2, CS_ERR, CS_R_ACK_4};
    if (entry->datasize > 4 || ack[entry->datasize] == CS_ERR) return CS_ERR;

    taskENTER_CRITICAL();
    bool ok = true;
    if (entry->obj) memcpy(data, entry->obj, entry->datasize);
    else ok = entry->update_func && entry->update_func(data);
    taskEXIT_CRITICAL();
    return ok ? ack[entry->datasize] : CS_ERR;
}

bool OD_wait_save(uint16_t index)
{
    const OD_entry_t *entry = find_entry(index);
    return entry && (entry->attribute & (ATTR_ROM | ATTR_SAVE));
}

uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size)
{
    const OD_entry_t *entry = find_entry(idx);
    bool ok = false;
    if (entry && (entry->attribute & ATTR_W) && size == entry->datasize) {
        if (entry->attribute & ATTR_ROM) ok = OD_store(entry, data);
        else if (entry->update_func) ok = entry->update_func(data);
        else if (entry->obj) {
            taskENTER_CRITICAL();
            memcpy(entry->obj, data, size);
            taskEXIT_CRITICAL();
            ok = true;
        }
    }
    memset(data, 0, 4);
    return ok ? CS_W_ACK : CS_ERR;
}
