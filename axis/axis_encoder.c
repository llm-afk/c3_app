#include "axis_encoder.h"
#include "axis_misc.h"

axis_encoder_cfg_t axis_encoder_cfg = {
    .pole_pairs = 16u,
    .gear_ratio = 25.0f,
    .period_s = 0.00005f,
    .pll_bw_hz = 100.0f,
    .pri_teeth = 24u,
    .sec_teeth = 25u,
    // 正电角度下主原码递减、副原码递增。零点均用方向对齐后的读数。
    .pri_reverse = true,
    .sec_reverse = false,
    .pri_zero = 16994u,       // 主原码 48542 反向
    .sec_zero = 9955u,
    .electrical_zero = 8781u, // 主原码 56755 反向
};
axis_encoder_fb_t axis_encoder_fb;
axis_encoder_output_t axis_encoder_output;

static struct {
    bool initialized;
    uint16_t last_angle, last_raw;
    int64_t position_counts;
    float phase_error;
    float counts_per_tick;
    float phase_gain;
    float speed_gain;
    float joint_rad_per_count;
    float joint_speed_scale;
    float electrical_speed_scale;
} enc;

static uint16_t align_direction(uint16_t raw, bool reverse)
{
    return reverse ? (uint16_t)(0u - raw) : raw;
}

static uint16_t corrected(uint16_t angle)
{
    const axis_encoder_cfg_t *c = &axis_encoder_cfg;
    if (c->table.length == AXIS_ENCODER_POINTS)
    {
        const uint16_t base = axis_encoder_table_correct(&c->table, angle);
        if (!axis_encoder_paired(&c->table)) return base;
        float x[4], error = 0;
        axis_encoder_basis(angle, axis_encoder_fb.sec_raw, x);
        for (unsigned i = 0; i < 4; i++) error += c->table.pair_q6[i] * x[i];
        return (uint16_t)(base - (int)(error / 64.f + (error >= 0 ? .5f : -.5f)));
    }
    if (c->sin2_counts == 0 && c->cos2_counts == 0) return angle;
    const axis_sincos_t v = axis_sincos((uint16_t)(2u * angle));
    return (uint16_t)(angle - (int)(c->sin2_counts*v.sin + c->cos2_counts*v.cos));
}

static uint16_t electrical_angle(uint16_t angle)
{
    const uint16_t delta = (uint16_t)(angle - axis_encoder_cfg.electrical_zero);
    return (uint16_t)((uint32_t)delta * axis_encoder_cfg.pole_pairs);
}

static uint16_t gcd(uint16_t a, uint16_t b)
{
    while (b != 0u) {
        const uint16_t remainder = a % b;
        a = b;
        b = remainder;
    }
    return a;
}

// 仅在上电时，用副编码器确定主轴圈数，圈内位置由主编码器决定。
static int64_t restore_position_counts(uint16_t pri_raw, uint16_t sec_raw)
{
    const axis_encoder_cfg_t *cfg = &axis_encoder_cfg;
    const uint16_t pri = (uint16_t)(pri_raw - cfg->pri_zero);
    const uint16_t sec = (uint16_t)(sec_raw - cfg->sec_zero);
    // 齿数比约分为 p/q，主轴转 q 圈时两路读数首次同时重复。
    const uint16_t divisor = gcd(cfg->pri_teeth, cfg->sec_teeth);
    const int64_t p = cfg->pri_teeth / divisor;
    const int64_t q = cfg->sec_teeth / divisor;
    const int64_t period = q * 65536;
    int64_t best_error = period;
    int64_t position = 0;

    // 将副轴的预测值和实测值都乘 q，按环形距离选最近的一圈。
    for (int64_t candidate = pri; candidate < period; candidate += 65536) {
        const int64_t predicted = candidate * p % period;
        int64_t error = predicted - sec * q;
        if (error < 0) error = -error;
        if (error > period / 2) error = period - error;
        if (error < best_error) {
            best_error = error;
            position = candidate;
        }
    }

    return position >= period / 2 ? position - period : position;
}

void axis_encoder_init(void)
{
    enc.initialized = false;
    if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return;

    const uint16_t pri = align_direction(axis_encoder_fb.pri_raw, axis_encoder_cfg.pri_reverse);
    const uint16_t sec = align_direction(axis_encoder_fb.sec_raw, axis_encoder_cfg.sec_reverse);
    const float dt = axis_encoder_cfg.period_s;
    const float rad_per_count = AXIS_TWO_PI_F / 65536.0f;

    // 临界阻尼二阶 PLL。将速度的 -3 dB 带宽换算为自然频率。
    const float z = AXIS_TWO_PI_F * axis_encoder_cfg.pll_bw_hz * dt * 1.553774f;
    const float g = 1.0f / (1.0f + 0.5f * z);

    enc.last_angle = corrected(pri);
    enc.last_raw = pri;
    enc.position_counts = restore_position_counts(pri, sec);
    enc.phase_error = 0.0f;
    enc.counts_per_tick = 0.0f;
    enc.phase_gain = 2.0f * z * g * g;
    enc.speed_gain = z * z * g * g;
    enc.joint_rad_per_count = rad_per_count / axis_encoder_cfg.gear_ratio;
    enc.joint_speed_scale = enc.joint_rad_per_count / dt;
    enc.electrical_speed_scale = rad_per_count * axis_encoder_cfg.pole_pairs / dt;
    axis_encoder_output = (axis_encoder_output_t){0};
    axis_encoder_output.theta_e = electrical_angle(enc.last_angle);
    axis_encoder_output.position_rad = (float)enc.position_counts * enc.joint_rad_per_count;
    enc.initialized = true;
}

bool axis_encoder_position_consistent(void)
{
    if (!enc.initialized || !axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return false;

    const axis_encoder_cfg_t *cfg = &axis_encoder_cfg;
    const uint16_t sec = align_direction(axis_encoder_fb.sec_raw, cfg->sec_reverse);
    const int64_t restored = restore_position_counts(enc.last_raw, sec);
    const int64_t period = (int64_t)(cfg->sec_teeth / gcd(cfg->pri_teeth, cfg->sec_teeth)) * 65536;
    return (restored - enc.position_counts) % period == 0;
}

void axis_encoder_realign(bool reverse)
{
    if (axis_encoder_cfg.pri_reverse != reverse) {
        axis_encoder_cfg.pri_zero = (uint16_t)(0u - axis_encoder_cfg.pri_zero);
        enc.position_counts = -enc.position_counts;
        axis_encoder_cfg.pri_reverse = reverse;
    }
    enc.last_raw = align_direction(axis_encoder_fb.pri_raw, reverse);
    enc.last_angle = corrected(enc.last_raw);
    enc.phase_error = enc.counts_per_tick = 0;
    axis_encoder_output.theta_e = electrical_angle(enc.last_angle);
    axis_encoder_output.omega_e_rad_s = axis_encoder_output.speed_rad_s = 0;
    axis_encoder_output.position_rad = (float)enc.position_counts * enc.joint_rad_per_count;
}

bool axis_encoder_zero(void)
{
    if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) return false;
    axis_encoder_cfg.pri_zero = align_direction(axis_encoder_fb.pri_raw, axis_encoder_cfg.pri_reverse);
    axis_encoder_cfg.sec_zero = align_direction(axis_encoder_fb.sec_raw, axis_encoder_cfg.sec_reverse);
    axis_encoder_init();
    return true;
}

void axis_encoder_loop(void)
{
    if (!enc.initialized) {
        axis_encoder_init();
        return;
    }
    if (!axis_encoder_fb.pri_valid || (axis_encoder_paired(&axis_encoder_cfg.table) && !axis_encoder_fb.sec_valid)) {
        // 保持输出，下一帧的增量会覆盖丢失的采样周期。
        enc.phase_error -= enc.counts_per_tick;
        return;
    }
    const uint16_t raw = align_direction(axis_encoder_fb.pri_raw, axis_encoder_cfg.pri_reverse);
    const uint16_t angle = corrected(raw);
    axis_encoder_output.theta_e = electrical_angle(angle);

    // 跨过零码时仍按最短方向累加，避免多圈位置在浮点累加中丢失小增量。
    const int32_t delta = (int32_t)(uint16_t)(angle - enc.last_angle + 32768) - 32768;
    enc.last_angle = angle;
    enc.position_counts += (int32_t)(uint16_t)(raw - enc.last_raw + 32768) - 32768;
    enc.last_raw = raw;

    // PLL 只跟踪本拍预测误差，速度单位为码/拍。
    enc.phase_error += (float)delta - enc.counts_per_tick;
    enc.counts_per_tick += enc.speed_gain * enc.phase_error;
    enc.phase_error -= enc.phase_gain * enc.phase_error;

    axis_encoder_output.position_rad = (float)enc.position_counts * enc.joint_rad_per_count;
    axis_encoder_output.speed_rad_s = enc.counts_per_tick * enc.joint_speed_scale;
    axis_encoder_output.omega_e_rad_s = enc.counts_per_tick * enc.electrical_speed_scale;
}
