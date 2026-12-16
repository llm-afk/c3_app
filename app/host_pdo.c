#include "host_pdo.h"
#include "axis.h"
#include "sys_control.h"
#include "sys_params.h"
#include "sys_update.h"
#include "task.h"
#include <math.h>
#include <string.h>

static int16_t can_temperature(float t)
{
    return isfinite(t) ? (int16_t)axis_clamp(t * 10, -32767, 32767) : INT16_MIN;
}

static bool parse_target(const uint8_t *data, axis_mit_cmd_t *cmd)
{
    uint16_t gains[2];
    memcpy(&cmd->position_rad, data, 4);
    memcpy(&cmd->speed_rad_s, data + 4, 4);
    memcpy(&cmd->torque_nm, data + 8, 4);
    memcpy(gains, data + 12, 4);

    cmd->kp = gains[0] * 0.01f;
    cmd->kd = gains[1] * 0.01f;
    return isfinite(cmd->position_rad) && isfinite(cmd->speed_rad_s) && isfinite(cmd->torque_nm);
}

static void pack_motion(uint8_t *data, const axis_fb_t *fb)
{
    const float motion[] = {fb->position_rad, fb->speed_rad_s, fb->output_torque_nm};
    const int16_t temps[] = {can_temperature(fb->motor_c), can_temperature(fb->driver_c)};
    const uint16_t fault = fb->fault;

    memcpy(data, motion, sizeof motion);
    memcpy(data + 12, temps, sizeof temps);
    memcpy(data + 16, &fault, sizeof fault);
}

bool host_pdo_exchange(com_can_frame_t *frame, uint16_t node)
{
    if (!sys_node_valid(node) || frame->can_id != MSG_ID_RPDO_5 + node ||
        canfd_dlc_to_len(frame->dlc) != 16) return false;
    axis_mit_cmd_t target;
    const bool valid = parse_target(frame->data, &target);
    // 五个目标一起发布，模式及一次性请求由主任务维护。
    taskENTER_CRITICAL();
    if (sys_update_state() == UPDATE_IDLE) {
        if (valid) axis_cmd.mit = target;
        else sys_invalid_target();
    }
    const axis_fb_t motor = axis_fb;
    taskEXIT_CRITICAL();

    memset(frame->data, 0, 20);
    pack_motion(frame->data, &motor);
    frame->can_id = MSG_ID_TPDO_5 + node;
    frame->dlc = canfd_len_to_dlc(motor.fault_latched ? 20 : 16);
    return true;
}
