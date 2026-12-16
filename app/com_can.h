#ifndef COM_CAN_H
#define COM_CAN_H

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "queue.h"

#define RX_QUEUE_DEPTH 8u

#define MSG_ID_SDO_SRV      0x580
#define MSG_ID_SDO_CLI      0x600

#define MSG_ID_RPDO_5       0x100
#define MSG_ID_TPDO_5       0x190

#define CS_R        0x40
#define CS_R_ACK_1  0x4F
#define CS_R_ACK_2  0x4B
#define CS_R_ACK_3  0x47
#define CS_R_ACK_4  0x43
#define CS_W_1      0x2F
#define CS_W_2      0x2B
#define CS_W_3      0x27
#define CS_W_4      0x23
#define CS_W_ACK    0x60
#define CS_ERR      0x80

typedef struct {
    uint16_t can_id;
    uint8_t dlc;
    uint8_t data[64];
} com_can_frame_t;

typedef struct {
    void (*enable_rx_irq)(void);
    bool (*send_fifo)(com_can_frame_t *frame);
} com_can_ops_t;

/* Standard SDO identifiers carry a message type and a 7-bit node ID. */
static inline uint16_t get_msg_id(uint16_t can_id)
{
    return (uint16_t)(can_id & 0x780u);
}

static inline uint16_t get_node_id(uint16_t can_id)
{
    return (uint16_t)(can_id & 0x07Fu);
}

/* Convert between raw DLC and payload bytes. Invalid values return 0xFF. */
static inline uint8_t canfd_dlc_to_len(unsigned dlc)
{
    static const uint8_t lengths[] = {
        0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64
    };
    return dlc < sizeof(lengths) ? lengths[dlc] : UINT8_MAX;
}

static inline uint8_t canfd_len_to_dlc(unsigned len)
{
    if (len <= 8u) {
        return (uint8_t)len;
    }

    switch (len) {
        case 12u: return 9u;
        case 16u: return 10u;
        case 20u: return 11u;
        case 24u: return 12u;
        case 32u: return 13u;
        case 48u: return 14u;
        case 64u: return 15u;
        default:  return UINT8_MAX;
    }
}

uint16_t com_can_node(void);

extern const com_can_ops_t com_can_ops;
extern QueueHandle_t com_can_rx_queue;

void com_can_rx_lost(void);
void com_can_init(void);
void com_can_task(void *argument);

#endif
