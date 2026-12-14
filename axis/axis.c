#include "axis.h"

axis_cfg_t axis_cfg = {
    .hw_overcurrent_a = 130.0f,
};

void axis_fast_loop(void)
{
    axis_ops.read_enc(&axis_encoder_fb);
}
