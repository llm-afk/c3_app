#include "com_can.h"
#include "od.h"
#include "task.h"
#include <string.h>

uint16_t node_id = 1; // 当前电机通信节点id

QueueHandle_t com_can_rx_queue;
static StaticQueue_t rx_queue_control;
static uint8_t rx_queue_storage[RX_QUEUE_DEPTH * sizeof(com_can_frame_t)];

static void parse_frame(com_can_frame_t *frame, uint16_t active_node)
{
    const uint16_t msg_id = get_msg_id(frame->can_id);

    switch (msg_id)
    {
        case MSG_ID_SDO_CLI:
        {
            if (get_node_id(frame->can_id) != active_node || frame->dlc != 8u) break;
            uint8_t cs = frame->data[3] == 0 ? frame->data[0] : CS_ERR;
            uint16_t idx = frame->data[1] | ((uint16_t)frame->data[2] << 8);
            uint8_t *data = &frame->data[4];

            switch (cs)
            {
                case CS_R:
                    frame->data[0] = OD_read(idx, data);
                    break;
                case CS_W_1:
                    frame->data[0] = od_write(idx, data, 1u);
                    break;
                case CS_W_2:
                    frame->data[0] = od_write(idx, data, 2u);
                    break;
                case CS_W_4:
                    frame->data[0] = od_write(idx, data, 4u);
                    break;
                default:
                    frame->data[0] = CS_ERR;
                    memset(data, 0, 4u);
                    break;
            }

            frame->can_id = MSG_ID_SDO_SRV | active_node;
            com_can_ops.send_fifo(frame);
            break;
        }
        case MSG_ID_RPDO_5: // 上位机数据交互
        default:
            break;
    }
}

void com_can_task(void *argument)
{
    (void)argument;
    com_can_rx_queue = xQueueCreateStatic(RX_QUEUE_DEPTH, sizeof(com_can_frame_t),
                                          rx_queue_storage, &rx_queue_control);
    configASSERT(com_can_rx_queue != NULL);
    /* Address changes take effect on reset. */
    if (node_id == 0 || node_id > 127u) node_id = 1;
    const uint16_t active_node = node_id;
    com_can_ops.enable_rx_irq(); // 开启canfd中断

    com_can_frame_t frame;
    while (1)
    {
        if (xQueueReceive(com_can_rx_queue, &frame, portMAX_DELAY) == pdPASS) {
            parse_frame(&frame, active_node);
        }
    }
}
