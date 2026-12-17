#include "sys_params.h"
#include "axis.h"
#include <math.h>
#include <string.h>

uint16_t node_id = 1;

static bool valid_node(const uint8_t *data) { return sys_node_valid(data[0]); }
static bool valid_bool(const uint8_t *data) { return data[0] <= 1; }
static bool valid_float(const uint8_t *data)
{
    float value;
    memcpy(&value, data, sizeof value);
    return isfinite(value);
}

static bool old_node(const uint8_t *data)
{
    uint16_t id;
    memcpy(&id, data, sizeof id);
    return sys_node_valid(id);
}

static bool old_encoder(const uint8_t *data)
{
    return data[offsetof(axis_encoder_cfg_t, pri_reverse)] <= 1 &&
           data[offsetof(axis_encoder_cfg_t, sec_reverse)] <= 1;
}

// 只读旧版记录，按实际长度匹配。旧结构缺少的末尾字段保留编译初值。
const sys_field_t legacy_fields[] = {
    {"node_id", &node_id, sizeof node_id, PARAM_NODE_ID, old_node},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, sin2_counts), PARAM_ENCODER, old_encoder},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, table), PARAM_ENCODER, old_encoder},
    {"axis_encoder_cfg", &axis_encoder_cfg, offsetof(axis_encoder_cfg_t, table) + offsetof(axis_encoder_table_t, pair_q6), PARAM_ENCODER, old_encoder},
    {"et", &axis_encoder_cfg.table, offsetof(axis_encoder_table_t, pair_q6), PARAM_ENCODER, NULL},
    {"axis_cfg", &axis_cfg, sizeof axis_cfg, PARAM_AXIS, NULL},
    {"axis_current_cfg", &axis_current_cfg, sizeof axis_current_cfg, PARAM_CURRENT, NULL},
    {"axis_mit_cfg", &axis_mit_cfg, sizeof axis_mit_cfg, PARAM_MIT, NULL},
    {"axis_encoder_calib_cfg", &axis_encoder_calib_cfg, offsetof(axis_encoder_calib_cfg_t, ramp_s), PARAM_ENCODER_CALIB, NULL},
    {"axis_encoder_calib_cfg", &axis_encoder_calib_cfg, offsetof(axis_encoder_calib_cfg_t, pair_turns), PARAM_ENCODER_CALIB, NULL},
    {"axis_offline_ident_cfg", &axis_offline_ident_cfg, sizeof axis_offline_ident_cfg, PARAM_OFFLINE_IDENT, NULL},
    {"axis_resistance_cfg", &axis_resistance_cfg, sizeof axis_resistance_cfg, PARAM_RESISTANCE, NULL},
    {"axis_protection_cfg", &axis_protection_cfg, sizeof axis_protection_cfg, PARAM_PROTECTION, NULL},
};
const size_t legacy_field_count = sizeof legacy_fields / sizeof legacy_fields[0];

// 一个 RAM 参数对应一个 FlashDB 键。
const sys_field_t sys_fields[] = {
    {"id",    &node_id,                                   1,  PARAM_NODE_ID,        valid_node},
    {"imax",  &axis_current_cfg.current_limit_a,          4,  PARAM_CURRENT,        valid_float},
    {"mod",   &axis_current_cfg.modulation,               4,  PARAM_CURRENT,        valid_float},
    {"dbw",   &axis_current_cfg.id_bw_hz,                 4,  PARAM_CURRENT,        valid_float},
    {"qbw",   &axis_current_cfg.iq_bw_hz,                 4,  PARAM_CURRENT,        valid_float},
    {"delay", &axis_current_cfg.pwm_delay_s,              4,  PARAM_CURRENT,        valid_float},
    {"tmax",  &axis_mit_cfg.torque_limit_nm,              4,  PARAM_MIT,            valid_float},
    {"hoc",   &axis_cfg.hw_overcurrent_a,                 4,  PARAM_AXIS,           valid_float},
    {"slew",  &axis_cfg.iq_slew_a_s,                      4,  PARAM_AXIS,           valid_float},
    {"cali",  &axis_encoder_calib_cfg.align_current_a,    4,  PARAM_ENCODER_CALIB,  valid_float},
    {"ramp",  &axis_encoder_calib_cfg.ramp_s,             4,  PARAM_ENCODER_CALIB,  valid_float},
    {"wait",  &axis_encoder_calib_cfg.settle_s,           4,  PARAM_ENCODER_CALIB,  valid_float},
    {"pair",  &axis_encoder_calib_cfg.pair_turns,         2,  PARAM_ENCODER_CALIB,  NULL},
    {"skip",  &axis_encoder_calib_cfg.skip_order,         2,  PARAM_ENCODER_CALIB,  NULL},
    {"scan",  &axis_encoder_calib_cfg.scan_rad_s,         4,  PARAM_ENCODER_CALIB,  valid_float},
    {"idi",   &axis_offline_ident_cfg.current_limit_a,    4,  PARAM_OFFLINE_IDENT,  valid_float},
    {"idhz",  &axis_offline_ident_cfg.excitation_hz,      4,  PARAM_OFFLINE_IDENT,  valid_float},
    {"pp",    &axis_encoder_cfg.pole_pairs,               2,  PARAM_ENCODER,        NULL},
    {"gear",  &axis_encoder_cfg.gear_ratio,               4,  PARAM_ENCODER,        valid_float},
    {"pll",   &axis_encoder_cfg.pll_bw_hz,                4,  PARAM_ENCODER,        valid_float},
    {"pt",    &axis_encoder_cfg.pri_teeth,                2,  PARAM_ENCODER,        NULL},
    {"st",    &axis_encoder_cfg.sec_teeth,                2,  PARAM_ENCODER,        NULL},
    {"pr",    &axis_encoder_cfg.pri_reverse,              1,  PARAM_ENCODER,        valid_bool},
    {"sr",    &axis_encoder_cfg.sec_reverse,              1,  PARAM_ENCODER,        valid_bool},
    {"pz",    &axis_encoder_cfg.pri_zero,                 2,  PARAM_ENCODER,        NULL},
    {"sz",    &axis_encoder_cfg.sec_zero,                 2,  PARAM_ENCODER,        NULL},
    {"ez",    &axis_encoder_cfg.electrical_zero,          2,  PARAM_ENCODER,        NULL},
    {"sin2",  &axis_encoder_cfg.sin2_counts,              4,  PARAM_ENCODER,        valid_float},
    {"cos2",  &axis_encoder_cfg.cos2_counts,              4,  PARAM_ENCODER,        valid_float},
    {"rmin",  &axis_resistance_cfg.min_current_a,         4,  PARAM_RESISTANCE,     valid_float},
    {"rstep", &axis_resistance_cfg.min_step_a,            4,  PARAM_RESISTANCE,     valid_float},
    {"rref",  &axis_resistance_cfg.winding_ref_ohm,       4,  PARAM_RESISTANCE,     valid_float},
    {"tref",  &axis_resistance_cfg.reference_c,           4,  PARAM_RESISTANCE,     valid_float},
    {"rser",  &axis_resistance_cfg.series_ohm,            4,  PARAM_RESISTANCE,     valid_float},
    {"mt",    &axis_protection_cfg.motor_trip_c,          4,  PARAM_PROTECTION,     valid_float},
    {"dt",    &axis_protection_cfg.driver_trip_c,         4,  PARAM_PROTECTION,     valid_float},
    {"hyst",  &axis_protection_cfg.hysteresis_c,          4,  PARAM_PROTECTION,     valid_float},
    {"rms",   &axis_protection_cfg.rated_rms_a,           4,  PARAM_PROTECTION,     valid_float},
    {"tau",   &axis_protection_cfg.thermal_tau_s,         4,  PARAM_PROTECTION,     valid_float},
    {"si",    &axis_protection_cfg.stall_current_a,       4,  PARAM_PROTECTION,     valid_float},
    {"sv",    &axis_protection_cfg.stall_speed_rad_s,     4,  PARAM_PROTECTION,     valid_float},
    {"stime", &axis_protection_cfg.stall_time_s,          4,  PARAM_PROTECTION,     valid_float},
    {"wt",    &axis_protection_cfg.winding_trip_c,        4,  PARAM_PROTECTION,     valid_float},
    {"rs",    &axis_current_cfg.resistance_ohm,           4,  PARAM_CURRENT,        valid_float},
    {"ld",    &axis_current_cfg.ld_h,                     4,  PARAM_CURRENT,        valid_float},
    {"lq",    &axis_current_cfg.lq_h,                     4,  PARAM_CURRENT,        valid_float},
    {"flux",  &axis_current_cfg.flux_wb,                  4,  PARAM_CURRENT,        valid_float},
    {"et",    &axis_encoder_cfg.table,                    sizeof(axis_encoder_cfg.table), PARAM_ENCODER,        NULL},
    {"tt",    &axis_torque_cfg,                           sizeof(axis_torque_cfg), PARAM_TORQUE,         NULL},
};
_Static_assert(sizeof(axis_torque_cfg_t) <= sizeof(axis_encoder_cfg_t), "increase FlashDB scratch size");
const size_t sys_field_count = sizeof sys_fields / sizeof sys_fields[0];

// 同一 RAM 字段可在不同协议中使用不同索引，长度也参与匹配。
const sys_field_t *sys_field_find(const void *ram, size_t size)
{
    for (size_t i = 0; i < sys_field_count; ++i) {
        const sys_field_t *field = &sys_fields[i];
        if (field->ram == ram && field->size == size) return field;
    }
    return NULL;
}
