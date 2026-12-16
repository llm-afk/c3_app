#include "update_sdo.h"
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

// 每次参数写只有一个应答，主任务确认落盘后发送。等待期间继续收发 PDO。
static com_can_frame_t pending_write;
static bool awaiting_save, awaiting_update;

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

static void handle_sdo(com_can_frame_t *frame, uint16_t node)
{
    if (get_node_id(frame->can_id) != node || (frame->dlc != 8u && frame->dlc != 15u)) return;

    const uint16_t index = frame->data[1] | ((uint16_t)frame->data[2] << 8);
    frame->can_id = MSG_ID_SDO_SRV | node;
    if (index == UPDATE_INDEX) {
        if (update_sdo_receive(frame, awaiting_save || awaiting_update)) {
            send_reply(frame);
        } else {
            pending_write = *frame;
            awaiting_update = true;
        }
        return;
    }
    if (frame->dlc != 8u) return;
    uint8_t *data = &frame->data[4];
    uint8_t cs = frame->data[3] == 0 ? frame->data[0] : CS_ERR;
    const bool write = cs != CS_R && OD_wait_save(index);
    if (write && (awaiting_save || awaiting_update)) cs = CS_ERR;

    switch (cs)
    {
        case CS_R:
            frame->data[0] = OD_read(index, data);
            break;
        case CS_W_1:
        case CS_W_4:
            frame->data[0] = od_write(index, data, cs == CS_W_1 ? 1u : 4u);
            break;
        case CS_W_2:
            frame->data[0] = od_write(index, data, 2u);
            break;
        default:
            frame->data[0] = CS_ERR;
            memset(data, 0, 4u);
            break;
    }

    if (write && frame->data[0] == CS_W_ACK) {
        pending_write = *frame;
        awaiting_save = true;
        return;
    }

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
        if (awaiting_save) {
            const unsigned op = sys_fb.op[OP_SAVE];
            if (op != OP_RUNNING) {
                pending_write.data[0] = op == OP_SUCCESS ? CS_W_ACK : CS_ERR;
                send_reply(&pending_write);
                awaiting_save = false;
            }
        }

        if (awaiting_update && update_sdo_result(&pending_write)) {
            send_reply(&pending_write);
            awaiting_update = false;
        }
        const TickType_t wait = awaiting_save || awaiting_update ? 1u : portMAX_DELAY;
        if (xQueueReceive(com_can_rx_queue, &frame, wait) == pdPASS) {
            if (lost_frames()) continue;
            parse_frame(&frame, active_node);
        }
    }
}
