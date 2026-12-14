#include "od.h"
#include "com_can.h"
#include "sys_params.h"
#include <string.h>

typedef struct {
    uint16_t index;
    void *obj;
    uint8_t datasize;
    uint8_t attribute;
    bool (*pre_write_func)(const uint8_t *data);
    void (*post_write_func)(void);
    size_t save_index;
} OD_entry_t;

static bool valid_node_id(const uint8_t *data)
{
    return data[0] >= 1u && data[0] <= 127u;
}

/* Sorted by index. MC transfers the node ID as one byte. */
static const OD_entry_t ODList[] = {
    {0x2040, &node_id, 1, ATTR_ROM | ATTR_RW, valid_node_id, NULL, 0},
};

static const OD_entry_t *find_entry(uint16_t index)
{
    size_t begin = 0;
    size_t end = sizeof(ODList) / sizeof(ODList[0]);

    while (begin < end)
    {
        const size_t mid = begin + (end - begin) / 2u;
        const OD_entry_t *entry = &ODList[mid];

        if (index == entry->index) {
            return entry;
        }
        if (index < entry->index) {
            end = mid;
        } else {
            begin = mid + 1u;
        }
    }

    return NULL;
}

uint8_t OD_read(uint16_t idx, uint8_t *data)
{
    memset(data, 0, 4u);
    const OD_entry_t *entry = find_entry(idx);
    if (entry == NULL || (entry->attribute & ATTR_R) == 0u) {
        return CS_ERR;
    }

    switch (entry->datasize) {
        case 1:
            memcpy(data, entry->obj, 1u);
            return CS_R_ACK_1;
        case 2:
            memcpy(data, entry->obj, 2u);
            return CS_R_ACK_2;
        case 3:
            memcpy(data, entry->obj, 3u);
            return CS_R_ACK_3;
        case 4:
            memcpy(data, entry->obj, 4u);
            return CS_R_ACK_4;
        default:
            return CS_ERR;
    }
}

uint8_t od_write(uint16_t idx, uint8_t *data, uint8_t size)
{
    uint8_t cs = CS_ERR;
    const OD_entry_t *entry = find_entry(idx);

    if (entry == NULL || (entry->attribute & ATTR_W) == 0u || entry->datasize != size ||
        (size != 1u && size != 2u && size != 4u)) {
        goto reply;
    }

    if (memcmp(entry->obj, data, size) == 0) {
        cs = CS_W_ACK;
        goto reply;
    }
    if (entry->pre_write_func != NULL && !entry->pre_write_func(data)) {
        goto reply;
    }

    switch (size) {
        case 1:
            memcpy(entry->obj, data, 1u);
            break;
        case 2:
            memcpy(entry->obj, data, 2u);
            break;
        case 4:
            memcpy(entry->obj, data, 4u);
            break;
    }
    if (entry->post_write_func != NULL) {
        entry->post_write_func();
    }
    if (entry->attribute & ATTR_ROM) {
        sys_params_request_save(entry->save_index);
    }
    cs = CS_W_ACK;

reply:
    memset(data, 0, 4u);
    return cs;
}
