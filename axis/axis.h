#ifndef AXIS_H
#define AXIS_H

#define AXIS_FAST_HZ 20000u

#include "axis_current_loop.h"
#include "axis_encoder.h"
#include "axis_encoder_calib.h"
#include "axis_misc.h"
#include "axis_mit.h"
#include "axis_torque.h"
#include "axis_offline_ident.h"
#include "axis_protection.h"
#include "axis_resistance.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float hw_overcurrent_a;  // 硬件过流保护阈值，双向相电流峰值 (A)，外设初始化时生效
    uint32_t reserved;       // 保持旧 FlashDB 布局
    float iq_slew_a_s;       // MIT的 Iq 变化率上限 (A/s)
} axis_cfg_t;

typedef enum {
    AXIS_MODE_DISABLED,
    AXIS_MODE_MIT,
} axis_mode_t;

typedef enum {
    AXIS_REQUEST_NONE,
    AXIS_REQUEST_ENCODER_CALIB,
    AXIS_REQUEST_OFFLINE_IDENT,
    AXIS_REQUEST_DISABLE,
    AXIS_REQUEST_CLEAR_FAULT,
    AXIS_REQUEST_ZERO,
} axis_request_t;

/* 一次性请求按 NONE 到非 NONE 的边沿触发，两次请求之间至少一拍慢环为 NONE。
 * 启动任务要求 mode 和实际状态均为失能，任务期间保持失能模式，显式 DISABLE 立即中断，无需等待 NONE。 */
typedef struct {
    axis_mode_t mode;        // 持续工作模式，默认失能
    axis_mit_cmd_t mit;      // 仅 MIT 模式使用
    axis_request_t request;  // 一次性请求
    uint32_t run_ms;         // MIT单次运行时限 (ms)，0 为持续，超时后须先给失能
} axis_cmd_t;

typedef enum {
    AXIS_INIT,
    AXIS_IDLE,
    AXIS_MIT,
    AXIS_ENCODER_CALIB = 4,
    AXIS_OFFLINE_IDENT,
} axis_state_t;

typedef enum {
    AXIS_TASK_NONE,
    AXIS_TASK_ENCODER_CALIB,
    AXIS_TASK_OFFLINE_IDENT,
    AXIS_TASK_ZERO,
} axis_task_t;

typedef enum {
    AXIS_TASK_IDLE,
    AXIS_TASK_RUNNING,
    AXIS_TASK_SUCCESS,
    AXIS_TASK_FAILED,
    AXIS_TASK_INTERRUPTED,
} axis_task_status_t;

typedef struct {
    axis_state_t state;                  // 实际运行状态
    axis_fault_t fault;                  // 系统故障原因，任务失败单独反馈
    axis_task_t task;                    // 当前或最近一次受理的任务
    axis_task_status_t task_status;       // 结束后保留至下一任务受理，结果见对应算法输出
    float motor_c;                       // 电机温度 (°C)
    float driver_c;                      // 驱动器温度 (°C)
    axis_phase_current_t current_offset; // 本次上电测得的三相零偏 (A)
    float kt_nm_a;                       // 1 A 查表值折算的参考力矩常数 (N·m/A)，相电流峰值
    float position_rad;
    float speed_rad_s;
    float vbus_v;
    float iq_cmd_a;                      // 电流环实际收到的指令
    float peak_current_a;                // 本次或最近一次运行的最大绝对相电流
    bool pwm_enabled;                    // 实测主输出状态
    uint32_t fault_latched;              // 本轮所有锁存故障，fault 为首次停机原因
    uint32_t fault_active;               // 仍阻止清故障的条件
    axis_resistance_output_t resistance;
    axis_protection_output_t protection;
    float iq_measured_a;
    float electromagnetic_torque_nm;
    float output_torque_nm;
    axis_encoder_fb_t encoder;          // 与位置反馈同一拍的原码及有效标志

    // 与任务状态一起发布，外部不读取运行中的算法上下文。
    uint8_t task_error;
    union {
        axis_offline_ident_result_t motor;
        struct {
            uint16_t electrical_zero;
            bool pri_reverse;
            bool sec_reverse;
        } encoder;
    } result;
} axis_fb_t;

// 空闲且无锁存错误，实际功率桥状态由调用方另行确认。
static inline bool axis_idle(const axis_fb_t *fb)
{
    return fb->state == AXIS_IDLE && !fb->fault_latched;
}

extern axis_cfg_t axis_cfg;
extern axis_cmd_t axis_cmd; // 主任务在慢环前写入
extern axis_fb_t axis_fb;   // 主任务在慢环后读取

typedef struct {
    void (*read_enc)(axis_encoder_fb_t *fb);
    void (*read_current)(axis_phase_current_t *current); // 三相电流 (A)，未扣除实测零偏
    float (*read_vbus)(void);        // 母线电压 (V)
    float (*read_motor_temp)(void);  // 电机温度 (°C)
    float (*read_driver_temp)(void); // 驱动器温度 (°C)
    bool (*read_pwm_state)(void);  // 读取三相主输出实际使能状态
    void (*set_pwm_state)(bool enable);  // 开关主输出，不停采样
    void (*set_pwm)(const axis_pwm_duty_t *duty);  // 写下一拍的三相占空比
    axis_fault_t (*read_pwm_trip)(void); // 平台锁存的停机原因，软件清故障不能复位硬件
} axis_ops_t;

extern const axis_ops_t axis_ops;

/* ADC DMA 完成中断调用，20 kHz。 */
void axis_fast_control(void);
void axis_fast_feedback(void);
static inline void axis_fast_loop(void)
{
    axis_fast_control();
    axis_fast_feedback();
}

/* 主任务周期调用，2 kHz。提交本拍的控制指令，取到新反馈时返回 true。 */
bool axis_slow_loop(const axis_cmd_t *cmd);
bool axis_config_valid(void);
// 失能时由主任务通知，快环在关桥期间更新模型缓存。
void axis_motor_refresh(void);
void axis_geometry_refresh(void);

#ifdef __cplusplus
}
#endif

#endif
