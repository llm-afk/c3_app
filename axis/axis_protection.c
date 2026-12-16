#include "axis_protection.h"
#include <math.h>

axis_protection_cfg_t axis_protection_cfg = {
    .motor_trip_c = 90.0f,
    .driver_trip_c = 85.0f,
    .hysteresis_c = 5.0f,
    // 持续额定电流、热常数、堵转工况和绕组温度基准尚未标定。
};
axis_protection_fb_t axis_protection_fb;
axis_protection_output_t axis_protection_output;

enum { BLOCK = 20 }; // 20 kHz 逐拍累计，1 ms 更新热状态
static struct {
    float dt, sum[3], heat[3], speed, remainder;
    unsigned samples;
    bool normal;
} thermal;

bool axis_protection_config_valid(void)
{
    const axis_protection_cfg_t *c = &axis_protection_cfg;
    return isfinite(c->motor_trip_c + c->driver_trip_c + c->hysteresis_c + c->rated_rms_a + c->thermal_tau_s +
                    c->stall_current_a + c->stall_speed_rad_s + c->stall_time_s + c->winding_trip_c) &&
           c->hysteresis_c > 0 && c->motor_trip_c > c->hysteresis_c && c->driver_trip_c > c->hysteresis_c &&
           c->thermal_tau_s >= 0 && (c->rated_rms_a == 0 || (c->rated_rms_a > 0 && c->thermal_tau_s > 0)) &&
           (c->stall_current_a == 0 ||
            (c->stall_current_a > 0 && c->stall_speed_rad_s > 0 && c->stall_time_s > 0)) &&
           (c->winding_trip_c == 0 || c->winding_trip_c > c->hysteresis_c);
}

void axis_protection_init(float period_s)
{
    thermal.dt = period_s * BLOCK;
    thermal.samples = 0;
    thermal.speed = 0;
    thermal.remainder = 0;
    for (unsigned j = 0; j < 3; ++j)
        thermal.heat[j] = thermal.sum[j] = 0;
    axis_protection_output = (axis_protection_output_t){0};
}

bool axis_temperature_recovered(float motor_c, float driver_c)
{
    const axis_protection_cfg_t *c = &axis_protection_cfg;
    return isfinite(motor_c) && isfinite(driver_c) &&
           motor_c < c->motor_trip_c - c->hysteresis_c &&
           driver_c < c->driver_trip_c - c->hysteresis_c;
}

static void check_temp(void)
{
    const axis_protection_cfg_t *c = &axis_protection_cfg;
    const axis_protection_fb_t *f = &axis_protection_fb;
    uint32_t active = axis_protection_output.active;
    if (!isfinite(f->motor_c) || !isfinite(f->driver_c)) active |= AXIS_FAULT_BIT(AXIS_FAULT_NTC);
    else {
        active &= ~AXIS_FAULT_BIT(AXIS_FAULT_NTC);
        if (f->motor_c >= c->motor_trip_c || f->driver_c >= c->driver_trip_c)
            active |= AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE);
        else if (axis_temperature_recovered(f->motor_c, f->driver_c))
            active &= ~AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE);
    }
    if (c->winding_trip_c > 0 && f->temperature_valid && isfinite(f->winding_c)) {
        if (f->winding_c >= c->winding_trip_c) active |= AXIS_FAULT_BIT(AXIS_FAULT_WINDING);
        else if (f->winding_c < c->winding_trip_c - c->hysteresis_c)
            active &= ~AXIS_FAULT_BIT(AXIS_FAULT_WINDING);
    }
    axis_protection_output.active = active;
}

void axis_protection_loop(void)
{
    const axis_protection_cfg_t *c = &axis_protection_cfg;
    const axis_protection_fb_t *f = &axis_protection_fb;
    axis_protection_output_t *out = &axis_protection_output;
    if (f->driven) {
        const axis_phase_current_t i = f->current;
        if (isfinite(i.ia + i.ib + i.ic)) {
            thermal.sum[0] += i.ia * i.ia;
            thermal.sum[1] += i.ib * i.ib;
            thermal.sum[2] += i.ic * i.ic;
        }
    }
    if (!thermal.samples) thermal.normal = true;
    thermal.normal &= f->driven && f->normal_control;
    thermal.speed += f->speed_rad_s;
    if (++thermal.samples < BLOCK) return;
    thermal.samples = 0;

    check_temp();
    const float dt = thermal.dt;
    const float speed = thermal.speed / BLOCK;
    thermal.speed = 0;
    const float mean_sq = (thermal.sum[0] + thermal.sum[1] + thermal.sum[2]) / (3 * BLOCK);
    // 长时间运行时保留被舍入的小增量。
    const float dose = mean_sq * dt - thermal.remainder;
    const float integrated = out->phase_i2t_a2s + dose;
    thermal.remainder = (integrated - out->phase_i2t_a2s) - dose;
    out->phase_i2t_a2s = integrated;
    if (c->rated_rms_a > 0 && c->thermal_tau_s > 0) {
        // 堵转时各相铜耗不同，分别按实际相电流发热，关桥后继续冷却。
        const float gain = dt / (c->thermal_tau_s + dt);
        const float scale = 1.0f / (BLOCK * c->rated_rms_a * c->rated_rms_a);
        float max_heat = 0;
        for (unsigned j = 0; j < 3; ++j) {
            thermal.heat[j] += gain * (thermal.sum[j] * scale - thermal.heat[j]);
            if (thermal.heat[j] > max_heat) max_heat = thermal.heat[j];
        }
        out->thermal_load = max_heat;
        if (max_heat >= 1) out->active |= AXIS_FAULT_BIT(AXIS_FAULT_I2T);
        else if (max_heat < 0.8f) out->active &= ~AXIS_FAULT_BIT(AXIS_FAULT_I2T);
    }
    for (unsigned j = 0; j < 3; ++j)
        thermal.sum[j] = 0;
    if (thermal.normal && c->stall_current_a > 0 && fabsf(speed) < c->stall_speed_rad_s &&
        2 * mean_sq >= c->stall_current_a * c->stall_current_a) {
        out->stall_s += dt;
        if (out->stall_s >= c->stall_time_s) out->active |= AXIS_FAULT_BIT(AXIS_FAULT_STALL);
    } else {
        out->stall_s = 0;
        out->active &= ~AXIS_FAULT_BIT(AXIS_FAULT_STALL);
    }
}
