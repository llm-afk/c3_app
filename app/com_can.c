#include <stdatomic.h>
#include "com_can.h"
#include "sys_control.h"
#include "sys_params.h"
#include "od.h"
#include "host_pdo.h"
#include "task.h"
#include <string.h>

uint16_t com_can_node(void)
{
    return sys_node_valid(node_id) ? node_id : 1;
}

QueueHandle_t com_can_rx_queue;
static StaticQueue_t rx_queue_control;
static uint8_t rx_queue_storage[RX_QUEUE_DEPTH * sizeof(com_can_frame_t)];

static void send_reply(com_can_frame_t *frame)
{
    (void)com_can_ops.send_fifo(frame);
}

// 中断只置位。即使连续丢帧，任务也只需撤销一次控制并清空旧指令。
static atomic_bool rx_lost;

void com_can_rx_lost(void)
{
    atomic_store(&rx_lost, true);
}

static bool lost_frames(void)
{
    if (!atomic_exchange(&rx_lost, false)) return false;
    sys_request(SYS_DISABLE);
    xQueueReset(com_can_rx_queue);
    return true;
}

// 临时 MC 接口只开放 0x2002。内部参数表和升级接收器不对 CAN 开放。
static void handle_sdo(com_can_frame_t *frame, uint16_t node)
{
    if (frame->can_id != MSG_ID_SDO_CLI + node || frame->dlc != 8u) return;

    uint8_t *d = frame->data;
    const uint16_t index = d[1] | ((uint16_t)d[2] << 8);
    uint8_t cs = CS_ERR;
    if (index == OD_CONTROL && !d[3]) {
        if (d[0] == CS_R) cs = OD_read(index, d + 4);
        else if (d[0] == CS_W_2) cs = od_write(index, d + 4, 2);
    }
    if (cs == CS_ERR) memset(d + 4, 0, 4);
    d[0] = cs;
    frame->can_id = MSG_ID_SDO_SRV + node;
    send_reply(frame);
}

static void parse_frame(com_can_frame_t *frame, uint16_t node)
{
    switch (get_msg_id(frame->can_id))
    {
        case MSG_ID_SDO_CLI:
            handle_sdo(frame, node);
            break;
        case MSG_ID_RPDO_5:
            if (host_pdo_exchange(frame, node)) send_reply(frame);
            break;
        default:
            break;
    }
}

void com_can_init(void)
{
    com_can_rx_queue = xQueueCreateStatic(RX_QUEUE_DEPTH, sizeof(com_can_frame_t),
                                          rx_queue_storage, &rx_queue_control);
    configASSERT(com_can_rx_queue != NULL);
}

void com_can_task(void *argument)
{
    (void)argument;
    // 节点地址重新上电后生效。
    const uint16_t active_node = com_can_node();
    com_can_ops.enable_rx_irq(); // 开启canfd中断

    com_can_frame_t frame;
    while (1)
    {
        if (xQueueReceive(com_can_rx_queue, &frame, portMAX_DELAY) == pdPASS) {
            if (lost_frames()) continue;
            parse_frame(&frame, active_node);
        }
    }
}
