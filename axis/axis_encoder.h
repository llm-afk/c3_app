#ifndef AXIS_ENCODER_H
#define AXIS_ENCODER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t pole_pairs; // 电机极对数
    float gear_ratio;    // 减速比，电机转数 / 关节转数
    float period_s;      // axis_encoder_loop 调用周期 (s)
    float pll_bw_hz;     // 二阶 PLL 速度估计带宽，远低于采样频率
    uint16_t pri_teeth;  // 主齿轮齿数
    uint16_t sec_teeth;  // 副齿轮齿数
    bool pri_reverse;    // 主编码器方向与算法正方向相反
    bool sec_reverse;    // 副编码器方向与算法正方向相反

    // 以下零点均为方向对齐后的机械角原码。
    uint16_t pri_zero;         // 关节标零时的主编码器读数
    uint16_t sec_zero;         // 关节标零时的副编码器读数
    uint16_t electrical_zero;  // 电角度为零时的主编码器读数
} axis_encoder_cfg_t;

/* 每机械圈 65536 码。仅在对应 valid 为真时使用该读数。 */
typedef struct {
    uint16_t pri_raw;
    uint16_t sec_raw;
    bool pri_valid;     // 本拍主编码器帧有效
    bool sec_valid;     // 最近一次副编码器帧有效
} axis_encoder_fb_t;

typedef struct {
    uint16_t theta_e;       // 电角度，每电周 65536 码
    float omega_e_rad_s;    // 电角速度
    float position_rad;     // 上电按齿轮重复周期恢复，运行中连续累计
    float speed_rad_s;      // 关节角速度
} axis_encoder_output_t;

extern axis_encoder_cfg_t axis_encoder_cfg;
extern axis_encoder_fb_t axis_encoder_fb;
extern axis_encoder_output_t axis_encoder_output;

/* 填好配置和静止时的有效双编码器反馈后调用。更改方向或零点后重新初始化。
 * 齿数与减速比均须为正。改变方向后，零点须使用新方向的坐标。
 * 主副齿数比约分为 p/q 时，上电关节位置范围为 [-πq, πq) / gear_ratio。 */
void axis_encoder_init(void);

/* 每拍调用一次，相邻主编码器样本间的转动须小于半圈。 */
void axis_encoder_loop(void);

#ifdef __cplusplus
}
#endif

#endif
