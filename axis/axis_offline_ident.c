#include "axis_offline_ident.h"
#include <math.h>

axis_offline_ident_cfg_t axis_offline_ident_cfg = {
    .period_s = 0.00005f,
    .current_limit_a = 8.0f,
    .excitation_hz = 625.0f, // 20 kHz 下每周期 32 拍，降低空载转子摆动的影响
};
axis_offline_ident_cmd_t axis_offline_ident_cmd;
axis_offline_ident_fb_t axis_offline_ident_fb;
axis_offline_ident_output_t axis_offline_ident_output;

typedef struct {
    enum { SETTLE, RESISTANCE, LD, LQ, ACCEL, COAST, BRAKE } stage;
    unsigned tick, cycle, steady;
    float u, i, du, di, start_iq, speed;
    axis_dq_t previous;
    axis_offline_ident_result_t result;
} experiment_t;
static experiment_t exp_data;

void axis_offline_ident_init(void)
{
    exp_data = (experiment_t){0};
    axis_offline_ident_output = (axis_offline_ident_output_t){.lock_angle = true};
}

static void stop(axis_offline_ident_error_t error)
{
    axis_offline_ident_output = (axis_offline_ident_output_t){
        .state = error == AXIS_IDENT_OK ? AXIS_OFFLINE_IDENT_DONE : AXIS_OFFLINE_IDENT_FAILED,
        .error = error,
    };
    if (error == AXIS_IDENT_OK) axis_offline_ident_output.result = exp_data.result;
}

static void next_stage(unsigned stage)
{
    exp_data.stage = stage;
    exp_data.tick = 0;
    exp_data.u = exp_data.i = exp_data.du = exp_data.di = 0;
}

static void measure_resistance(experiment_t *e, float t, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;

    // 同极性高低平台作差，减少死区固定压降的影响。跳过每段前半的过渡过程。
    float sign = t <= 0.04f ? 1.0f : -1.0f;
    out->id = sign > 0 ? amp : amp * 0.4f;
    if ((t > 0.02f && t <= 0.04f) || t > 0.06f) {
        e->u += sign * v.d;
        e->i += sign * i.d;
    }
    if (t >= 0.08f) {
        if (e->i * dt < 0.006f * amp) {
            stop(AXIS_IDENT_RESISTANCE);
            return;
        }
        e->result.resistance_ohm = e->u / e->i;
        if (!(e->result.resistance_ohm > 0 && e->result.resistance_ohm < 10)) {
            stop(AXIS_IDENT_RESISTANCE);
            return;
        }
        next_stage(LD);
    }
}

static void measure_inductance(experiment_t *e, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;

    // 对 u - Ri 和每拍电流增量做同频正交投影，避免直接对含噪电流求导。
    const bool d = e->stage == LD;
    const unsigned n = e->cycle;
    const axis_sincos_t ref = axis_sincos((uint16_t)((e->tick % n) * 65536u / n));
    const float ac = amp < 5 ? amp : 5;
    if (d) out->id = ac * ref.sin;
    else out->iq = ac * ref.sin;
    if (e->tick > 4 * n) {
        const float now = d ? i.d : i.q;
        const float last = d ? e->previous.d : e->previous.q;
        const float u = (d ? v.d : v.q) - e->result.resistance_ohm * (now + last) * 0.5f;
        e->u += u * ref.sin;
        e->du += u * ref.cos;
        e->i += (now - last) * ref.sin;
        e->di += (now - last) * ref.cos;
    }
    if (e->tick >= 16 * n) {
        const float norm = e->i * e->i + e->di * e->di;
        const axis_offline_ident_error_t failure = d ? AXIS_IDENT_LD : AXIS_IDENT_LQ;
        if (norm < 25.0f * ac * ac) {
            stop(failure);
            return;
        }
        float l = dt * (e->u * e->i + e->du * e->di) / norm;
        if (!(l > 0 && l < 0.1f)) {
            stop(failure);
            return;
        }
        if (d) e->result.ld_h = l;
        else e->result.lq_h = l;
        next_stage(d ? LQ : ACCEL);
    }
}

static void measure_flux(experiment_t *e, float t, float dt, float amp)
{
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const axis_dq_t i = axis_offline_ident_fb.current_a;
    const axis_dq_t v = axis_offline_ident_fb.voltage_v;
    const float w = axis_offline_ident_fb.omega_e_rad_s;

    if (e->stage == ACCEL) {
        // 只在空载下测磁链。限制加速电流和加速时间，速度不足则直接减速退出。
        out->iq = axis_clamp((135.0f - e->speed) * 0.02f, 0, amp < 2 ? amp : 2);
        if (e->speed >= 95.0f) next_stage(COAST);
        else if (t >= 0.20f) {
            out->error = AXIS_IDENT_NO_SPEED;
            next_stage(BRAKE);
        }
    } else if (e->stage == COAST) {
        // 零电流指令滑行，避开带载死区压降。对 q 轴方程积分，扣除电感储能项。
        if (t <= 0.003f) e->start_iq = i.q;
        else {
            e->u += v.q - e->result.resistance_ohm * i.q - w * e->result.ld_h * i.d;
            e->i += w;
        }
        if (t >= 0.03f || e->speed < 25) {
            if (e->i * dt > 0.15f)
                e->result.flux_wb = (e->u - e->result.lq_h * (i.q - e->start_iq) / dt) / e->i;
            next_stage(BRAKE);
        }
    } else {
        const float limit = amp < 1.5f ? amp : 1.5f;
        out->iq = axis_clamp(-0.01f * e->speed, -limit, limit);
        if (t >= 0.15f) {
            if (fabsf(e->speed) >= 10) stop(AXIS_IDENT_BRAKE);
            else if (out->error) stop(out->error);
            else if (!(e->result.flux_wb > 0 && e->result.flux_wb < 1.0f)) stop(AXIS_IDENT_FLUX);
            else stop(AXIS_IDENT_OK);
        }
    }
}

bool axis_offline_ident_valid(const axis_offline_ident_cfg_t *cfg)
{
    if (!(cfg->period_s > 0 && cfg->period_s < .001f && cfg->excitation_hz > 0 &&
          cfg->current_limit_a > 0 && isfinite(cfg->current_limit_a))) return false;
    // 先计算采样频率，避免 20 Hz 下浮点乘法将 1000 拍舍入到上限之外。
    const float n = (1.0f / cfg->period_s) / cfg->excitation_hz;
    return n >= 16 && n <= 1000;
}

void axis_offline_ident_loop(void)
{
    const axis_offline_ident_cfg_t *cfg = &axis_offline_ident_cfg;
    const axis_offline_ident_fb_t *fb = &axis_offline_ident_fb;
    axis_offline_ident_output_t *out = &axis_offline_ident_output;
    experiment_t *e = &exp_data;
    const float dt = cfg->period_s, amp = cfg->current_limit_a;
    const float w = fb->omega_e_rad_s;
    const axis_dq_t v = fb->voltage_v, i = fb->current_a;

    if (!axis_offline_ident_cmd.run) {
        axis_offline_ident_init();
        return;
    }

    if (out->state == AXIS_OFFLINE_IDENT_IDLE) {
        if (!axis_offline_ident_valid(cfg)) {
            stop(AXIS_IDENT_BAD_CONFIG);
            return;
        }
        e->cycle = (unsigned)((1.0f / dt) / cfg->excitation_hz + 0.5f);
        out->state = AXIS_OFFLINE_IDENT_RUNNING;
    }
    if (out->state != AXIS_OFFLINE_IDENT_RUNNING) return;

    // PLL 单拍尖峰不作为静止依据。低通用于判断持续转动，保留独立瞬时上限。
    e->speed += dt / (0.0015f + dt) * (w - e->speed);
    if (!fb->valid || !isfinite(i.d + i.q + v.d + v.q + w)) {
        stop(AXIS_IDENT_BAD_FEEDBACK);
        return;
    }
    if (fabsf(w) > 220 || fabsf(e->speed) > 170 ||
        (e->stage < ACCEL && fabsf(e->speed) > (e->stage == SETTLE ? 80.0f : 35.0f))) {
        stop(AXIS_IDENT_MOTION);
        return;
    }

    const float t = (float)++e->tick * dt;
    out->lock_angle = e->stage < ACCEL;
    out->id = out->iq = 0;

    if (e->stage == SETTLE) {
        // 对齐时转子可能短暂摆动。单独等待电流和转速连续稳定，期间不参与测量。
        out->id = amp * axis_clamp(t / 0.05f, 0, 1);
        if (t >= 0.05f && fabsf(e->speed) < 12 && fabsf(i.d - amp) < 1.5f) ++e->steady;
        else e->steady = 0;
        if ((float)e->steady * dt >= 0.02f) next_stage(RESISTANCE);
        else if (t >= 0.35f) stop(AXIS_IDENT_MOTION);
    } else if (e->stage == RESISTANCE) {
        measure_resistance(e, t, dt, amp);
    } else if (e->stage == LD || e->stage == LQ) {
        measure_inductance(e, dt, amp);
    } else {
        measure_flux(e, t, dt, amp);
    }

    e->previous = i;
}
