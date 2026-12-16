#include "update_sdo.h"
#include "sys_update.h"
#include <string.h>

static void reply(com_can_frame_t *frame, uint8_t cs, uint32_t value)
{
    frame->dlc = 8;
    frame->data[0] = cs;
    memcpy(frame->data + 4, &value, 4);
}

bool update_sdo_receive(com_can_frame_t *frame, bool busy)
{
    const uint8_t cmd = frame->data[3];
    const uint8_t cs = frame->data[0];
    uint32_t value;
    memcpy(&value, frame->data + 4, 4);

    if (!cmd && cs == CS_R && frame->dlc == 8 && update_port.supported()) {
        reply(frame, CS_R_ACK_4, sys_update_state());
        return true;
    }

    const bool block = cmd == UPDATE_BLOCK && frame->dlc == 15 && cs == UPDATE_DATA_CS;
    const bool control = (cmd == UPDATE_BEGIN || cmd == UPDATE_COMMIT) && frame->dlc == 8 && cs == CS_W_4;
    const bool abort = cmd == UPDATE_ABORT && frame->dlc == 8 && cs == CS_W_1;
    if (!busy && (block || control || abort) &&
        sys_update_submit(cmd, value, block ? frame->data + 8 : NULL)) return false;

    reply(frame, CS_ERR, 0);
    return true;
}

bool update_sdo_result(com_can_frame_t *frame)
{
    uint32_t received;
    bool ok;
    if (!sys_update_result(&ok, &received)) return false;
    reply(frame, ok ? CS_W_ACK : CS_ERR, received);
    return true;
}
