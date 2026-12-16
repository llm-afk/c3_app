#ifndef AXIS_PROTECTION_H
#define AXIS_PROTECTION_H

#include "axis_misc.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    AXIS_FAULT_NONE,
    AXIS_FAULT_PWM_STATE,
    AXIS_FAULT_CURRENT_OFFSET,
    AXIS_FAULT_ENCODER,
    AXIS_FAULT_VBUS,
    AXIS_FAULT_COMMAND,
    AXIS_FAULT_CONFIG,
    AXIS_FAULT_CURRENT,
    AXIS_FAULT_TIMEOUT,
    AXIS_FAULT_TEMPERATURE,
    AXIS_FAULT_BREAK,
    AXIS_FAULT_NTC,
    AXIS_FAULT_STALL,
    AXIS_FAULT_I2T,
    AXIS_FAULT_WINDING,
    AXIS_FAULT_PWM_DMA,
    AXIS_FAULT_PWM_DEADLINE,
    AXIS_FAULT_PWM_WINDOW,
} axis_fault_t;

#define AXIS_FAULT_BIT(code) (1u << (code))
#define AXIS_RESET_REQUIRED_MASK (AXIS_FAULT_BIT(AXIS_FAULT_CONFIG) | \
    AXIS_FAULT_BIT(AXIS_FAULT_BREAK) | AXIS_FAULT_BIT(AXIS_FAULT_PWM_DMA) | \
    AXIS_FAULT_BIT(AXIS_FAULT_PWM_DEADLINE) | AXIS_FAULT_BIT(AXIS_FAULT_PWM_WINDOW) | \
    AXIS_FAULT_BIT(AXIS_FAULT_WINDING))

typedef struct {
    float motor_trip_c;       // 电机 NTC 停机阈值 (°C)
    float driver_trip_c;      // 驱动器 NTC 停机阈值 (°C)
    float hysteresis_c;       // 清故障前所需的回差 (°C)
    float rated_rms_a;        // 持续相电流有效值 (A)，设为 0 时关闭热模型，启用前先配置热时间常数
    float thermal_tau_s;      // 绕组热时间常数 (s)
    float stall_current_a;    // 低速持续电流阈值 (dq 合成峰值 A)，0 关闭
    float stall_speed_rad_s;  // 关节角速度幅值上限 (rad/s)
    float stall_time_s;       // 持续时间 (s)
    float winding_trip_c;     // 电阻测温停机阈值 (°C)，0 关闭
} axis_protection_cfg_t;

typedef struct {
    axis_phase_current_t current; // 去偏后的实测相电流 (A)
    float motor_c, driver_c;
    float speed_rad_s;
    float winding_c;
    bool temperature_valid;
    bool driven;
    bool normal_control;          // 仅 MIT 和主动阻尼做低速持续电流判定
} axis_protection_fb_t;

typedef struct {
    uint32_t active;          // 当前保护条件位图，锁存与清除由 axis 管理
    float phase_i2t_a2s;      // 各相平方和的三相平均积分，用于核对发热输入
    float thermal_load;       // 最热相归一化热负荷，模型启用时 1 对应持续额定值
    float stall_s;            // 低速大电流连续时间 (s)
} axis_protection_output_t;

extern axis_protection_cfg_t axis_protection_cfg;
extern axis_protection_fb_t axis_protection_fb;
extern axis_protection_output_t axis_protection_output;

bool axis_protection_config_valid(void);
void axis_protection_init(float period_s);
bool axis_temperature_recovered(float motor_c, float driver_c);
void axis_protection_loop(void);

#ifdef __cplusplus
}
#endif
#endif
