#ifndef AXIS_RESISTANCE_H
#define AXIS_RESISTANCE_H

#include "axis_misc.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float min_current_a;      // 同极性平台的最小 |Iq| (A)
    float min_step_a;         // 平台间的最小 |ΔIq| (A)
    float winding_ref_ohm;    // 已知温度下的绕组相电阻 (Ω)，0 表示未标定
    float reference_c;        // 参考绕组温度 (°C)
    float series_ohm;         // 参考工况下单相串联电阻 (Ω)
} axis_resistance_cfg_t;

typedef struct {
    float period_s;           // 控制周期 (s)
    float nominal_ohm;        // 仅用于筛选与限速，不能代替温度标定
    float ld_h;
    float lq_h;
    float flux_wb;
    uint16_t pole_pairs;
} axis_resistance_motor_t;

typedef struct {
    bool observe;             // MIT/阻尼且反馈有效，其他状态仅更新时效
    float iq_ref_a;
    axis_dq_t current_a;
    float voltage_q_v;        // 与电流增量对应的已施加 q 轴电压估计
    float omega_e_rad_s;
} axis_resistance_fb_t;

typedef struct {
    float effective_ohm;      // 含串联电阻的相电阻估计
    float winding_c;          // 仅 temperature_valid 为真时可用
    float age_s;
    uint32_t accepted;        // 通过筛选的候选个数
    bool valid;               // 至少 5 个候选且最近 5 s 内有新观测
    bool temperature_valid;
} axis_resistance_output_t;

extern axis_resistance_cfg_t axis_resistance_cfg;
extern axis_resistance_fb_t axis_resistance_fb;
extern axis_resistance_output_t axis_resistance_output;

void axis_resistance_init(const axis_resistance_motor_t *motor);
void axis_resistance_loop(void);

#ifdef __cplusplus
}
#endif
#endif
