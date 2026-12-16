#include "axis_resistance.h"
#include <math.h>

axis_resistance_cfg_t axis_resistance_cfg = {
    .min_current_a = 3.0f,
    .min_step_a = 3.0f,
};
axis_resistance_fb_t axis_resistance_fb;
axis_resistance_output_t axis_resistance_output;

typedef struct {
    float iq, voltage, speed;
    uint32_t tick;
} plateau_t;

typedef struct {
    axis_resistance_motor_t motor;
    unsigned hz, tick, age, filter_tick;
    unsigned stable, samples, count, index, windows;
    float reference, initial_iq, sum_iq, sum_v, sum_speed;
    float candidates[5];
    plateau_t a, b;
} observer_t;

static observer_t obs;

void axis_resistance_init(const axis_resistance_motor_t *motor)
{
    obs = (observer_t){.motor = *motor, .hz = (unsigned)(1.0f / motor->period_s + 0.5f)};
    axis_resistance_output = (axis_resistance_output_t){0};
}

static float median(void)
{
    float v[5];
    for (int j = 0; j < 5; ++j) {
        int i = j;
        while (i && v[i - 1] > obs.candidates[j]) {
            v[i] = v[i - 1];
            --i;
        }
        v[i] = obs.candidates[j];
    }
    return v[2];
}

static void filter(void)
{
    const axis_resistance_cfg_t *cfg = &axis_resistance_cfg;
    axis_resistance_output_t *out = &axis_resistance_output;
    if (obs.count < 5) return;
    const float target = median();
    if (!out->valid) out->effective_ohm = target;
    else {
        const float step = 0.0004f * obs.motor.nominal_ohm;
        out->effective_ohm += axis_clamp(0.1f * (target - out->effective_ohm), -step, step);
    }
    out->valid = true;
    const float winding = out->effective_ohm - cfg->series_ohm;
    out->temperature_valid = cfg->winding_ref_ohm > 0 && winding > 0;
    if (out->temperature_valid) {
        out->winding_c = (234.5f + cfg->reference_c) * winding / cfg->winding_ref_ohm - 234.5f;
    }
}

// 三个平台 A-B-A 在同一电流极性、近似相同转速下作差，消除固定压降和一阶慢漂。
static void accept_window(plateau_t c)
{
    const axis_resistance_cfg_t *cfg = &axis_resistance_cfg;
    if (obs.windows &&
        (obs.b.iq * c.iq <= 0 || fabsf(obs.b.speed - c.speed) > 4.0f || c.tick - obs.b.tick > obs.hz / 2))
        obs.windows = 0;
    if (obs.windows && fabsf(c.iq - obs.b.iq) < 0.5f) {
        obs.b = c;
        return;
    }
    if (obs.windows == 2 && fabsf(obs.a.iq - c.iq) < 0.5f && fabsf(obs.a.speed - c.speed) <= 4.0f) {
        const float f = (float)(obs.b.tick - obs.a.tick) / (float)(c.tick - obs.a.tick);
        const float di = obs.b.iq - (obs.a.iq + f * (c.iq - obs.a.iq));
        const float du = obs.b.voltage - (obs.a.voltage + f * (c.voltage - obs.a.voltage));
        if (fabsf(di) >= cfg->min_step_a) {
            const float r = du / di;
            if (r >= 0.5f * obs.motor.nominal_ohm && r <= 2.0f * obs.motor.nominal_ohm) {
                obs.candidates[obs.index] = r;
                obs.index = (obs.index + 1) % 5;
                if (obs.count < 5) ++obs.count;
                ++axis_resistance_output.accepted;
                obs.age = 0;
            }
        }
    }
    obs.a = obs.b;
    obs.b = c;
    if (obs.windows < 2) ++obs.windows;
}

void axis_resistance_loop(void)
{
    const axis_resistance_fb_t *in = &axis_resistance_fb;
    axis_resistance_output_t *out = &axis_resistance_output;
    const axis_resistance_motor_t *m = &obs.motor;
    ++obs.tick;
    if (obs.age < 5 * obs.hz && ++obs.age == 5 * obs.hz) {
        obs.count = obs.index = 0;
        out->valid = out->temperature_valid = false;
    }
    if (++obs.filter_tick >= obs.hz / 10) {
        obs.filter_tick = 0;
        out->age_s = (float)obs.age * m->period_s;
        filter();
    }
    if (!in->observe || fabsf(in->iq_ref_a) < axis_resistance_cfg.min_current_a ||
        !isfinite(in->iq_ref_a + in->current_a.q + in->current_a.d + in->voltage_q_v + in->omega_e_rad_s)) {
        obs.windows = obs.samples = obs.stable = 0;
        return;
    }
    if (fabsf(in->iq_ref_a - obs.reference) > 0.15f || fabsf(in->current_a.d) > 1.5f ||
        fabsf(in->current_a.q - in->iq_ref_a) > 1.5f) {
        obs.reference = in->iq_ref_a;
        obs.samples = obs.stable = 0;
        return;
    }
    if (obs.stable < obs.hz / 100) {
        ++obs.stable;
        return;
    }
    if (!obs.samples) {
        obs.initial_iq = in->current_a.q;
        obs.sum_iq = obs.sum_v = obs.sum_speed = 0;
    }
    obs.sum_iq += in->current_a.q;
    obs.sum_speed += in->omega_e_rad_s;
    obs.sum_v += in->voltage_q_v - in->omega_e_rad_s * (m->flux_wb + m->ld_h * in->current_a.d);
    if (++obs.samples < obs.hz / 25) return;
    // 近静止时至少 40 ms，转动时覆盖整机械圈。短行程不满足条件就跳过。
    float travel = fabsf(obs.sum_speed * m->period_s);
    if (travel > 0.2f && travel < AXIS_TWO_PI_F * m->pole_pairs) {
        if (obs.samples >= obs.hz / 3) obs.samples = 0;
        return;
    }
    const float inv = 1.0f / (float)obs.samples;
    float u = obs.sum_v * inv - m->lq_h * (in->current_a.q - obs.initial_iq) * inv / m->period_s;
    accept_window((plateau_t){obs.sum_iq * inv, u, obs.sum_speed * inv, obs.tick});
    obs.samples = 0;
}
