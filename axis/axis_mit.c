#include "axis_mit.h"
#include "axis_misc.h"
#include <math.h>

axis_mit_cfg_t axis_mit_cfg = {
    .torque_limit_nm = 157.5f, // 3.15 N·m/A × 50 A，最终仍受电流上限约束
};
axis_mit_cmd_t axis_mit_cmd;
axis_mit_fb_t axis_mit_fb;
axis_mit_output_t axis_mit_output;

void axis_mit_init(void)
{
    axis_mit_output.torque_nm = 0.0f;
}

void axis_mit_loop(void)
{
    const axis_mit_cmd_t *cmd = &axis_mit_cmd;
    const float torque = cmd->kp * (cmd->position_rad - axis_mit_fb.position_rad) +
                         cmd->kd * (cmd->speed_rad_s - axis_mit_fb.speed_rad_s) + cmd->torque_nm;
    const float limit = axis_mit_cfg.torque_limit_nm;
    axis_mit_output.torque_nm =
        isfinite(torque) && isfinite(limit) && limit >= 0.0f ? axis_clamp(torque, -limit, limit) : NAN;
}
