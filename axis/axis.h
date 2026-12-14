#ifndef AXIS_H
#define AXIS_H

#include "axis_encoder.h"
#include "axis_misc.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float hw_overcurrent_a;  // 硬件过流保护阈值，双向相电流峰值 (A)，外设初始化时生效
} axis_cfg_t;

extern axis_cfg_t axis_cfg;

typedef struct {
    void (*read_enc)(axis_encoder_fb_t *fb);
    /* 首拍关桥提交，此后每拍提交一次下一周期的三相占空比，范围 [0, 1]。 */
    void (*write_pwm)(const axis_pwm_duty_t *duty);
} axis_ops_t;

extern const axis_ops_t axis_ops;

void axis_fast_loop(void);

#ifdef __cplusplus
}
#endif

#endif
