#include "od.h"
#include "sys_control.h"
#include "sys_params.h"
#include "sys_update.h"
#include <string.h>

static uint16_t host_status_word(const sys_status_t *s, const axis_fb_t *motor)
{
    uint16_t word = 0;

    if (s->phase == SYS_READY) word |= 1u << 0;
    if (motor->pwm_enabled) word |= 1u << 1;
    if (motor->state == AXIS_MIT) word |= 1u << 2;
    if (motor->fault_latched) word |= 1u << 3;
    if (s->storage_error) word |= 1u << 4;
    if (motor->state == AXIS_ENCODER_CALIB) word |= 1u << 5;
    if (motor->state == AXIS_OFFLINE_IDENT) word |= 1u << 6;
    if (s->phase == SYS_SERVICE) word |= 1u << 7;

    if (s->op[OP_CALIB] == OP_SUCCESS) word |= 1u << 8;
    if (s->op[OP_IDENT] == OP_SUCCESS) word |= 1u << 9;
    if (s->encoder_dirty) word |= 1u << 10;
    if (motor->fault_active) word |= 1u << 11;
    if (motor->fault_latched & AXIS_RESET_REQUIRED_MASK) word |= 1u << 12;
    if (motor->state == AXIS_MIT || motor->task_status == AXIS_TASK_RUNNING) word |= 1u << 13;
    if (s->updating) word |= 1u << 15;
    return word;
}

bool OD_store(const OD_entry_t *entry, const uint8_t *data)
{
    return sys_write_param(entry->obj, data, entry->datasize);
}

// MC 控制字低字节为一次性命令，消费后清零。读回值不代表 MOS 状态。
static uint16_t control_word;

static bool control(uint8_t *data)
{
    sys_action_t action;
    switch (data[0]) {
        case 0x01: action = SYS_ENABLE; break;
        case 0x02: action = SYS_DISABLE; break;
        default: return false;
    }
    if (!sys_request(action)) return false;
    control_word = (uint16_t)data[1] << 8;
    return true;
}

static bool save(uint8_t *data) { return data[0] == 1 && sys_save_request(); }
static bool apply_motor(uint8_t *data) { return data[0] == 1 && sys_apply_ident(); }
static bool retry_encoder(uint8_t *data) { return data[0] == 1 && sys_retry_encoder_save(); }

static bool status(uint8_t *data)
{
    const uint16_t word = host_status_word(&sys_fb, &axis_fb);
    memcpy(data, &word, sizeof word);
    return true;
}

static bool state(uint8_t *data)
{
    data[0] = axis_fb.state;
    data[1] = axis_fb.task;
    data[2] = axis_fb.task_status;
    data[3] = axis_fb.pwm_enabled;
    return true;
}

static bool action(uint8_t *data)
{
    data[0] = sys_fb.action;
    data[1] = sys_fb.result;
    data[2] = axis_fb.task_error;
    data[3] = sys_fb.phase;
    return true;
}

static bool motor_result(uint8_t *data, const float *value)
{
    if (axis_fb.task != AXIS_TASK_OFFLINE_IDENT || axis_fb.task_status != AXIS_TASK_SUCCESS)
        return false;
    memcpy(data, value, 4);
    return true;
}

static bool resistance(uint8_t *d) { return motor_result(d, &axis_fb.result.motor.resistance_ohm); }
static bool ld(uint8_t *d) { return motor_result(d, &axis_fb.result.motor.ld_h); }
static bool lq(uint8_t *d) { return motor_result(d, &axis_fb.result.motor.lq_h); }
static bool flux(uint8_t *d) { return motor_result(d, &axis_fb.result.motor.flux_wb); }

static bool calibration(uint8_t *data)
{
    if (axis_fb.task != AXIS_TASK_ENCODER_CALIB || axis_fb.task_status != AXIS_TASK_SUCCESS)
        return false;
    memcpy(data, &axis_fb.result.encoder.electrical_zero, 2);
    data[2] = axis_fb.result.encoder.pri_reverse | (axis_fb.result.encoder.sec_reverse << 1);
    return true;
}

static bool word(uint8_t *data, uint32_t value)
{
    memcpy(data, &value, 4);
    return true;
}

static bool fault(uint8_t *d) { return word(d, axis_fb.fault); }
static bool loaded(uint8_t *d) { return word(d, sys_params_status.loaded); }
static bool failed(uint8_t *d) { return word(d, sys_params_status.failed); }
static bool boot(uint8_t *d) { return word(d, update_port.supported() ? C3_BOOT_MAGIC : 0); }
static bool image_length(uint8_t *d) { return word(d, update_port.image_length()); }
static bool image_crc(uint8_t *d) { return word(d, update_port.image_crc()); }
static bool update_state(uint8_t *d) { return word(d, sys_update_state()); }

static bool effective_r(uint8_t *data)
{
    if (!axis_fb.resistance.valid) return false;
    memcpy(data, &axis_fb.resistance.effective_ohm, 4);
    return true;
}

static bool winding_c(uint8_t *data)
{
    if (!axis_fb.resistance.temperature_valid) return false;
    memcpy(data, &axis_fb.resistance.winding_c, 4);
    return true;
}

// 索引严格递增。读取优先使用对象地址，无地址时调用取值函数。
// 普通 ROM 写由系统保存，RAM 动作由回调提交。
const OD_entry_t ODList[] = {
    {0x2002, &control_word,                              2, ATTR_RAM | ATTR_RW,             control},
    {0x2040, &node_id,                                   1, ATTR_ROM | ATTR_RW,             NULL},
    {0x2100, NULL,                                       2, ATTR_RAM | ATTR_R,              status},
    {0x2101, &sys_fb.op[OP_ZERO],                        1, ATTR_RAM | ATTR_R,              NULL},
    {0x2102, &sys_fb.op[OP_CALIB],                       1, ATTR_RAM | ATTR_R,              NULL},
    {0x2103, &sys_fb.op[OP_IDENT],                       1, ATTR_RAM | ATTR_R,              NULL},
    {0x2104, &sys_fb.op[OP_SAVE],                        1, ATTR_RAM | ATTR_RW | ATTR_SAVE, save},
    {0x2105, &sys_fb.phase,                              1, ATTR_RAM | ATTR_R,              NULL},
    {0x2106, NULL,                                       1, ATTR_RAM | ATTR_W | ATTR_SAVE,  apply_motor},
    {0x2108, NULL,                                       1, ATTR_RAM | ATTR_W | ATTR_SAVE,  retry_encoder},

    {0x2110, NULL,                                       4, ATTR_RAM | ATTR_R,              state},
    {0x2111, NULL,                                       4, ATTR_RAM | ATTR_R,              action},
    {0x2113, &axis_fb.vbus_v,                            4, ATTR_RAM | ATTR_R,              NULL},
    {0x2114, &axis_fb.iq_cmd_a,                          4, ATTR_RAM | ATTR_R,              NULL},
    {0x2115, &axis_fb.iq_measured_a,                     4, ATTR_RAM | ATTR_R,              NULL},
    {0x2116, &axis_fb.peak_current_a,                    4, ATTR_RAM | ATTR_R,              NULL},
    {0x2117, NULL,                                       4, ATTR_RAM | ATTR_R,              fault},
    {0x2118, NULL,                                       4, ATTR_RAM | ATTR_R,              resistance},
    {0x2119, NULL,                                       4, ATTR_RAM | ATTR_R,              ld},
    {0x211A, NULL,                                       4, ATTR_RAM | ATTR_R,              lq},
    {0x211B, NULL,                                       4, ATTR_RAM | ATTR_R,              flux},
    {0x211C, NULL,                                       4, ATTR_RAM | ATTR_R,              calibration},

    {0x2200, &axis_current_cfg.current_limit_a,          4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2201, &axis_current_cfg.modulation,               4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2202, &axis_current_cfg.id_bw_hz,                 4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2203, &axis_current_cfg.iq_bw_hz,                 4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2204, &axis_current_cfg.pwm_delay_s,              4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2210, &axis_mit_cfg.torque_limit_nm,              4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2212, &axis_cfg.iq_slew_a_s,                      4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2213, &axis_cfg.hw_overcurrent_a,                 4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2220, &axis_encoder_calib_cfg.align_current_a,    4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2221, &axis_encoder_calib_cfg.ramp_s,             4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2222, &axis_encoder_calib_cfg.settle_s,           4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2223, &axis_encoder_calib_cfg.scan_rad_s,         4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2224, &axis_encoder_calib_cfg.pair_turns,         2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2225, &axis_encoder_calib_cfg.skip_order,         2, ATTR_ROM | ATTR_RW,             NULL},

    {0x2230, &axis_offline_ident_cfg.current_limit_a,    4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2231, &axis_offline_ident_cfg.excitation_hz,      4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2250, &axis_encoder_cfg.pole_pairs,               2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2251, &axis_encoder_cfg.gear_ratio,               4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2252, &axis_encoder_cfg.pll_bw_hz,                4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2253, &axis_encoder_cfg.pri_teeth,                2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2254, &axis_encoder_cfg.sec_teeth,                2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2255, &axis_encoder_cfg.pri_reverse,              1, ATTR_ROM | ATTR_RW,             NULL},
    {0x2256, &axis_encoder_cfg.sec_reverse,              1, ATTR_ROM | ATTR_RW,             NULL},
    {0x2257, &axis_encoder_cfg.pri_zero,                 2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2258, &axis_encoder_cfg.sec_zero,                 2, ATTR_ROM | ATTR_RW,             NULL},
    {0x2259, &axis_encoder_cfg.electrical_zero,          2, ATTR_ROM | ATTR_RW,             NULL},
    {0x225A, &axis_encoder_cfg.sin2_counts,              4, ATTR_ROM | ATTR_RW,             NULL},
    {0x225B, &axis_encoder_cfg.cos2_counts,              4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2260, &axis_resistance_cfg.min_current_a,         4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2261, &axis_resistance_cfg.min_step_a,            4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2262, &axis_resistance_cfg.winding_ref_ohm,       4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2263, &axis_resistance_cfg.reference_c,           4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2264, &axis_resistance_cfg.series_ohm,            4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2270, &axis_protection_cfg.motor_trip_c,          4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2271, &axis_protection_cfg.driver_trip_c,         4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2272, &axis_protection_cfg.hysteresis_c,          4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2273, &axis_protection_cfg.rated_rms_a,           4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2274, &axis_protection_cfg.thermal_tau_s,         4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2275, &axis_protection_cfg.stall_current_a,       4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2276, &axis_protection_cfg.stall_speed_rad_s,     4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2277, &axis_protection_cfg.stall_time_s,          4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2278, &axis_protection_cfg.winding_trip_c,        4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2300, &axis_current_cfg.resistance_ohm,           4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2301, &axis_current_cfg.ld_h,                     4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2302, &axis_current_cfg.lq_h,                     4, ATTR_ROM | ATTR_RW,             NULL},
    {0x2303, &axis_current_cfg.flux_wb,                  4, ATTR_ROM | ATTR_RW,             NULL},

    {0x2504, &axis_fb.fault_active,                      4, ATTR_RAM | ATTR_R,              NULL},
    {0x2505, &axis_fb.fault_latched,                     4, ATTR_RAM | ATTR_R,              NULL},
    {0x2506, NULL,                                       4, ATTR_RAM | ATTR_R,              loaded},
    {0x2507, NULL,                                       4, ATTR_RAM | ATTR_R,              failed},
    {0x2508, &axis_fb.kt_nm_a,                           4, ATTR_RAM | ATTR_R,              NULL},
    {0x250A, NULL,                                       4, ATTR_RAM | ATTR_R,              boot},
    {0x250B, NULL,                                       4, ATTR_RAM | ATTR_R,              image_length},
    {0x250C, NULL,                                       4, ATTR_RAM | ATTR_R,              image_crc},
    {0x250D, NULL,                                       4, ATTR_RAM | ATTR_R,              update_state},

    {0x2532, NULL,                                       4, ATTR_RAM | ATTR_R,              effective_r},
    {0x2533, NULL,                                       4, ATTR_RAM | ATTR_R,              winding_c},
};

const size_t ODObjsCount = sizeof ODList / sizeof ODList[0];
