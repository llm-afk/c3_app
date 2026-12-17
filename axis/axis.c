#include "axis.h"
#include <math.h>
#include <stdatomic.h>

#define OFFSET_SAMPLES 100u
#define ENCODER_SETTLE_SAMPLES 40u  // 2 kHz 慢环，借用零偏自检的前 20 ms
#define OFFSET_LIMIT_A 3.0f

#define SLOW_TIMEOUT_TICKS (AXIS_FAST_HZ / 100u)

axis_cfg_t axis_cfg = {
    .hw_overcurrent_a = 130.0f,
    .iq_slew_a_s = 1000.0f,
};
axis_cmd_t axis_cmd;
axis_fb_t axis_fb;

// 单核：主任务只发布完整指令，快环中断读当前槽。反馈在慢环取走前不覆盖。
typedef struct {
    axis_cmd_t cmd;
    float motor_c, driver_c;
} input_t;

static input_t inputs[2];
static _Atomic unsigned published;
static axis_fb_t snapshot;
static _Atomic bool ready;
static axis_fb_t fb;
static enum { BRIDGE_OFF, PRELOAD, ON } bridge;
static bool armed;
static bool config_ok;
static uint32_t ticks_left;
static unsigned offset_count;
static axis_phase_current_t sum;
static axis_dq_t applied_v;
static uint16_t ident_angle;
static bool thermal_started;
static bool position_ready;
static bool tracking;

static bool positive(float x)
{
    return x > 0 && isfinite(x);
}

bool axis_config_valid(void)
{
    const axis_current_cfg_t *c = &axis_current_cfg;
    const axis_encoder_cfg_t *e = &axis_encoder_cfg;
    const axis_encoder_calib_cfg_t *a = &axis_encoder_calib_cfg;
    const axis_offline_ident_cfg_t *o = &axis_offline_ident_cfg;
    return axis_torque_valid() && c->period_s == 1.0f / AXIS_FAST_HZ && e->period_s == c->period_s &&
        a->period_s == c->period_s && o->period_s == c->period_s &&
        e->pole_pairs >= 3 && a->pole_pairs == e->pole_pairs &&
        positive(e->gear_ratio) && e->pri_teeth && e->sec_teeth &&
        axis_encoder_table_valid(&e->table, e->pole_pairs) &&
        (e->sin2_counts*e->sin2_counts + e->cos2_counts*e->cos2_counts) *
            e->pole_pairs * e->pole_pairs <= (65536.f/24)*(65536.f/24) &&
        positive(e->pll_bw_hz) && e->pll_bw_hz < AXIS_FAST_HZ / 10 &&
        positive(c->resistance_ohm) && positive(c->ld_h) && positive(c->lq_h) &&
        positive(c->flux_wb) && positive(c->id_bw_hz) && positive(c->iq_bw_hz) &&
        c->pwm_delay_s >= 0 && c->pwm_delay_s <= 2 * c->period_s &&
        c->modulation > 0 && c->modulation <= 1 &&
        c->current_limit_a > 0 && c->current_limit_a <= 100 &&
        axis_cfg.hw_overcurrent_a > c->current_limit_a && axis_cfg.hw_overcurrent_a <= 130 &&
        positive(axis_cfg.iq_slew_a_s) &&
        positive(axis_mit_cfg.torque_limit_nm) && positive(a->align_current_a) &&
        a->align_current_a <= c->current_limit_a && positive(a->scan_rad_s) &&
        positive(a->settle_s) && positive(a->ramp_s) && axis_encoder_calib_timeout_ms() &&
        positive(o->current_limit_a) &&
        o->current_limit_a <= c->current_limit_a && positive(o->excitation_hz) &&
        axis_protection_config_valid() && positive(axis_resistance_cfg.min_current_a) &&
        positive(axis_resistance_cfg.min_step_a) && axis_resistance_cfg.winding_ref_ohm >= 0 &&
        axis_resistance_cfg.series_ohm >= 0 &&
        isfinite(axis_resistance_cfg.winding_ref_ohm + axis_resistance_cfg.series_ohm +
                 axis_resistance_cfg.reference_c) &&
        (!axis_protection_cfg.winding_trip_c || axis_resistance_cfg.winding_ref_ohm > 0);
}

static void stop(axis_fault_t fault, axis_task_status_t result)
{
    axis_ops.set_pwm_state(false);
    if (axis_ops.read_pwm_state()) {
        fb.fault_latched |= AXIS_FAULT_BIT(AXIS_FAULT_PWM_STATE);
        if (!fault) fault = AXIS_FAULT_PWM_STATE;
    }
    if (fault) fb.fault_latched |= AXIS_FAULT_BIT(fault);
    bridge = BRIDGE_OFF;
    axis_current_cmd = (axis_current_cmd_t){0};
    axis_mit_init();
    if (config_ok) axis_current_loop_init();
    if (fb.task_status == AXIS_TASK_RUNNING) {
        fb.task_status = fault ? AXIS_TASK_FAILED : result;
        axis_encoder_calib_cmd.run = false;
        axis_offline_ident_cmd.run = false;
        if (fb.task == AXIS_TASK_ENCODER_CALIB &&
            axis_encoder_calib_output.state == AXIS_ENCODER_CALIB_RUNNING) axis_encoder_calib_init();
        if (fb.task == AXIS_TASK_OFFLINE_IDENT &&
            axis_offline_ident_output.state == AXIS_OFFLINE_IDENT_RUNNING) axis_offline_ident_init();
    }
    fb.state = AXIS_IDLE;
    fb.fault = fault;
    armed = false;
}

static float peak(axis_phase_current_t x)
{
    if (!isfinite(x.ia) || !isfinite(x.ib) || !isfinite(x.ic)) return INFINITY;
    float ab = fabsf(x.ia) > fabsf(x.ib) ? fabsf(x.ia) : fabsf(x.ib);
    return ab > fabsf(x.ic) ? ab : fabsf(x.ic);
}

static _Atomic bool refresh_motor, refresh_geometry;

void axis_geometry_refresh(void)
{
    atomic_store_explicit(&refresh_geometry, true, memory_order_release);
    axis_motor_refresh();
}

void axis_motor_refresh(void)
{
    atomic_store_explicit(&refresh_motor, true, memory_order_release);
}

static void init_observer(void)
{
    axis_resistance_init(&(axis_resistance_motor_t){
        .period_s = axis_current_cfg.period_s,
        .nominal_ohm = axis_current_cfg.resistance_ohm,
        .ld_h = axis_current_cfg.ld_h,
        .lq_h = axis_current_cfg.lq_h,
        .flux_wb = axis_current_cfg.flux_wb,
        .pole_pairs = axis_encoder_cfg.pole_pairs,
    });
}

static axis_fault_t check_environment(void)
{
    if (!positive(axis_current_fb.vbus_v)) return AXIS_FAULT_VBUS;
    if (!isfinite(fb.motor_c) || !isfinite(fb.driver_c)) return AXIS_FAULT_NTC;
    if (fb.motor_c >= axis_protection_cfg.motor_trip_c ||
        fb.driver_c >= axis_protection_cfg.driver_trip_c) return AXIS_FAULT_TEMPERATURE;
    return AXIS_FAULT_NONE;
}

// 关桥后每个慢环周期仅取一组原始样本。重新清故障时不沿用旧均值。
static void initialize(axis_phase_current_t raw, bool fresh)
{
    if (!offset_count) {
        axis_ops.set_pwm_state(false);
        if (axis_ops.read_pwm_state()) {
            stop(AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
            return;
        }
        config_ok = axis_config_valid();
        if (!config_ok) {
            stop(AXIS_FAULT_CONFIG, AXIS_TASK_FAILED);
            return;
        }
        if (!thermal_started) {
            axis_protection_init(axis_current_cfg.period_s);
            thermal_started = true;
        }
        init_observer();
        if (!position_ready) tracking = false;
        sum = (axis_phase_current_t){0};
        offset_count = 1;
        return;
    }
    if (!fresh) return;
    // 冷启动时，CRC 正确的最初几帧角度仍可能处在磁编码器滤波器的收敛过程中。
    if (!tracking && offset_count >= ENCODER_SETTLE_SAMPLES &&
        axis_encoder_fb.pri_valid && axis_encoder_fb.sec_valid) {
        axis_encoder_init();
        tracking = true;
    }
    if (peak(raw) > OFFSET_LIMIT_A) {
        stop(AXIS_FAULT_CURRENT_OFFSET, AXIS_TASK_FAILED);
        return;
    }
    sum.ia += raw.ia;
    sum.ib += raw.ib;
    sum.ic += raw.ic;
    if (++offset_count <= OFFSET_SAMPLES) return;
    if (!tracking || !axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid ||
        (!position_ready && !axis_encoder_position_consistent())) {
        stop(AXIS_FAULT_ENCODER, AXIS_TASK_FAILED);
        return;
    }
    axis_fault_t fault = axis_ops.read_pwm_trip();
    if (!fault && axis_ops.read_pwm_state()) fault = AXIS_FAULT_PWM_STATE;
    if (!fault) fault = check_environment();
    if (fault) {
        stop(fault, AXIS_TASK_FAILED);
        return;
    }
    // 故障后重新自检不丢失此前累计的整圈位置。
    position_ready = true;
    fb.current_offset = (axis_phase_current_t){
        sum.ia / OFFSET_SAMPLES, sum.ib / OFFSET_SAMPLES, sum.ic / OFFSET_SAMPLES,
    };
    fb.kt_nm_a = axis_torque_from_iq(1.0f);
    axis_current_loop_init();
    fb.state = AXIS_IDLE;
}

static bool valid_mit(const axis_mit_cmd_t *m)
{
    return isfinite(m->position_rad) && isfinite(m->speed_rad_s) &&
           isfinite(m->torque_nm) && m->kp >= 0 && isfinite(m->kp) &&
           m->kd >= 0 && isfinite(m->kd);
}

static axis_fault_t check_inputs(const axis_cmd_t *cmd)
{
    if (fb.state == AXIS_MIT && !valid_mit(&cmd->mit)) return AXIS_FAULT_COMMAND;
    if (!axis_encoder_fb.pri_valid || (((bridge != ON && fb.state != AXIS_ENCODER_CALIB) || axis_encoder_paired(&axis_encoder_cfg.table)) &&
        !axis_encoder_fb.sec_valid)) return AXIS_FAULT_ENCODER;
    const axis_fault_t fault = check_environment();
    if (fault) return fault;
    const float measured = peak(axis_current_fb.current);
    if (measured > fb.peak_current_a) fb.peak_current_a = measured;
    if (measured > axis_current_cfg.current_limit_a + 5.0f) return AXIS_FAULT_CURRENT;
    if (fb.state == AXIS_ENCODER_CALIB && measured > axis_encoder_calib_cfg.align_current_a + 5.0f)
        return AXIS_FAULT_CURRENT;
    if (fb.state == AXIS_OFFLINE_IDENT && measured > axis_offline_ident_cfg.current_limit_a + 5.0f)
        return AXIS_FAULT_CURRENT;
    return AXIS_FAULT_NONE;
}

static void start(axis_state_t state, uint32_t run_ms)
{
    armed = false;
    fb.state = state;
    fb.peak_current_a = 0;
    ticks_left = run_ms ? run_ms * (AXIS_FAST_HZ / 1000) : UINT32_MAX;
    if (state == AXIS_ENCODER_CALIB || state == AXIS_OFFLINE_IDENT) {
        fb.task_error = 0;
        fb.task_status = AXIS_TASK_RUNNING;
        if (state == AXIS_ENCODER_CALIB) {
            fb.task = AXIS_TASK_ENCODER_CALIB;
            axis_encoder_calib_init();
            if (!axis_encoder_calib_valid(&axis_encoder_calib_cfg)) {
                fb.task_error = AXIS_CALIB_BAD_CONFIG;
                stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
                return;
            }
            axis_encoder_calib_cmd.run = true;
        } else {
            fb.task = AXIS_TASK_OFFLINE_IDENT;
            ident_angle = axis_encoder_output.theta_e;
            axis_offline_ident_init();
            if (!axis_offline_ident_valid(&axis_offline_ident_cfg)) {
                fb.task_error = AXIS_IDENT_BAD_CONFIG;
                stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
                return;
            }
            axis_offline_ident_cmd.run = true;
        }
    }
    if (!axis_config_valid()) {
        stop(AXIS_FAULT_CONFIG, AXIS_TASK_FAILED);
        return;
    }
    fb.kt_nm_a = axis_torque_from_iq(1.0f);
    axis_current_loop_init();
    axis_mit_init();
    applied_v = (axis_dq_t){0};
}


static void control(const axis_cmd_t *cmd)
{
    axis_mit_fb = (axis_mit_fb_t){axis_encoder_output.position_rad, axis_encoder_output.speed_rad_s};
    axis_mit_cmd = cmd->mit;
    axis_mit_loop();
    const float step = axis_cfg.iq_slew_a_s * axis_current_cfg.period_s;
    const float target = axis_torque_to_iq(axis_mit_output.torque_nm,
                                           axis_current_cfg.current_limit_a);
    axis_current_cmd.id = 0;
    axis_current_cmd.iq += axis_clamp(target - axis_current_cmd.iq, -step, step);
}

static void calibrate(void)
{
    axis_encoder_calib_fb = (axis_encoder_calib_fb_t){
        .pri_raw = axis_encoder_fb.pri_raw, .pri_valid = axis_encoder_fb.pri_valid,
        .sec_raw = axis_encoder_fb.sec_raw, .sec_valid = axis_encoder_fb.sec_valid,
    };
    axis_encoder_calib_loop();
    const axis_encoder_calib_output_t *out = &axis_encoder_calib_output;
    if (out->state != AXIS_ENCODER_CALIB_RUNNING) {
        stop(AXIS_FAULT_NONE, out->state == AXIS_ENCODER_CALIB_DONE ? AXIS_TASK_SUCCESS : AXIS_TASK_FAILED);
        if (fb.task_status == AXIS_TASK_SUCCESS) {
            axis_encoder_cfg.electrical_zero = out->result.electrical_zero;
            axis_encoder_cfg.sin2_counts = out->result.sin2_counts;
            axis_encoder_cfg.cos2_counts = out->result.cos2_counts;
            axis_encoder_cfg.table = out->result.table;
            axis_encoder_realign(out->result.pri_reverse);

            fb.result.encoder.electrical_zero = axis_encoder_cfg.electrical_zero;
            fb.result.encoder.pri_reverse = axis_encoder_cfg.pri_reverse;
            fb.result.encoder.sec_reverse = axis_encoder_cfg.sec_reverse;
        } else {
            fb.task_error = out->error;
        }
        return;
    }
    axis_current_fb.theta_e = out->theta_e;
    axis_current_fb.omega_e_rad_s = out->omega_e_rad_s;
    axis_current_cmd = (axis_current_cmd_t){out->id, out->iq};
}

static void identify(void)
{
    const axis_offline_ident_output_t *out = &axis_offline_ident_output;
    const uint16_t angle = out->lock_angle ? ident_angle : axis_current_fb.theta_e;
    axis_offline_ident_fb = (axis_offline_ident_fb_t){
        .current_a = axis_abc_to_dq(axis_current_fb.current, axis_sincos(angle)),
        .voltage_v = applied_v,
        .omega_e_rad_s = axis_current_fb.omega_e_rad_s,
        .valid = axis_encoder_fb.pri_valid,
    };
    axis_offline_ident_loop();
    if (out->state != AXIS_OFFLINE_IDENT_RUNNING) {
        stop(AXIS_FAULT_NONE, out->state == AXIS_OFFLINE_IDENT_DONE ? AXIS_TASK_SUCCESS : AXIS_TASK_FAILED);
        if (fb.task_status == AXIS_TASK_SUCCESS) {
            fb.result.motor = out->result;
        } else {
            fb.task_error = out->error;
        }
        return;
    }
    if (out->lock_angle) {
        axis_current_fb.theta_e = ident_angle;
        axis_current_fb.omega_e_rad_s = 0;
    }
    axis_current_cmd = (axis_current_cmd_t){out->id, out->iq};
}

static void dispatch(const input_t *in, axis_request_t request, bool stale)
{
    const axis_cmd_t *cmd = &in->cmd;
    fb.fault_active = axis_protection_output.active;
    const axis_fault_t trip = axis_ops.read_pwm_trip();
    if (trip) fb.fault_active |= AXIS_FAULT_BIT(trip);
    if (fb.fault_latched) {
        if (axis_ops.read_pwm_state()) {
            fb.fault_active |= AXIS_FAULT_BIT(AXIS_FAULT_PWM_STATE);
            axis_ops.set_pwm_state(false);
        }
        if (!positive(axis_current_fb.vbus_v)) fb.fault_active |= AXIS_FAULT_BIT(AXIS_FAULT_VBUS);
        if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid)
            fb.fault_active |= AXIS_FAULT_BIT(AXIS_FAULT_ENCODER);
        fb.fault_active |= fb.fault_latched & AXIS_RESET_REQUIRED_MASK;
        fb.fault_latched |= fb.fault_active;
        // 只允许单独的过温故障自动恢复。叠加故障仍按最严格的条件处理。
        const bool cooled = fb.fault_latched == AXIS_FAULT_BIT(AXIS_FAULT_TEMPERATURE) &&
                            axis_temperature_recovered(fb.motor_c, fb.driver_c);
        if ((cooled || request == AXIS_REQUEST_CLEAR_FAULT) &&
            cmd->mode == AXIS_MODE_DISABLED && !stale && !fb.fault_active) {
            fb.fault = AXIS_FAULT_NONE;
            fb.fault_latched = 0;
            fb.state = AXIS_INIT;
            offset_count = 0;
        }
        return;
    }
    if (fb.fault_active) {
        fb.fault_latched = fb.fault_active;
        stop((axis_fault_t)__builtin_ctz(fb.fault_active), AXIS_TASK_FAILED);
        return;
    }
    if ((bridge == ON) != axis_ops.read_pwm_state()) {
        stop(AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
        return;
    }
    if ((unsigned)cmd->mode > AXIS_MODE_MIT ||
        (unsigned)cmd->request > AXIS_REQUEST_ZERO ||
        cmd->run_ms > UINT32_MAX / (AXIS_FAST_HZ / 1000)) {
        stop(AXIS_FAULT_COMMAND, AXIS_TASK_FAILED);
        return;
    }
    const bool disabled = cmd->mode == AXIS_MODE_DISABLED;
    const axis_state_t mode = AXIS_MIT;
    if (fb.state == AXIS_IDLE) {
        if (atomic_exchange_explicit(&refresh_geometry, false, memory_order_acquire)) {
            if (!axis_encoder_fb.pri_valid || !axis_encoder_fb.sec_valid) {
                stop(AXIS_FAULT_ENCODER, AXIS_TASK_FAILED);
                return;
            }
            axis_encoder_init();
        }
        if (atomic_load_explicit(&refresh_motor, memory_order_acquire)) {
            fb.kt_nm_a = axis_torque_from_iq(1.0f);
            init_observer();
            axis_current_loop_init();
            atomic_store_explicit(&refresh_motor, false, memory_order_release);
        }
        if (disabled && cmd->request == AXIS_REQUEST_NONE) armed = true;
        if (!armed || stale) return;
        if (disabled && request == AXIS_REQUEST_ZERO) {
            fb.task = AXIS_TASK_ZERO;
            fb.task_error = 0;
            fb.task_status = fabsf(axis_encoder_output.speed_rad_s) < 0.05f && axis_encoder_zero()
                           ? AXIS_TASK_SUCCESS : AXIS_TASK_FAILED;
            armed = false;
            return;
        }
        if (disabled && request == AXIS_REQUEST_ENCODER_CALIB)
            start(AXIS_ENCODER_CALIB, axis_encoder_calib_timeout_ms());
        else if (disabled && request == AXIS_REQUEST_OFFLINE_IDENT) start(AXIS_OFFLINE_IDENT, 22000);
        else if (!disabled && cmd->request == AXIS_REQUEST_NONE) start(mode, cmd->run_ms);
        else return;
        if (fb.state == AXIS_IDLE) return;
    } else if (fb.task_status == AXIS_TASK_RUNNING) {
        if (!disabled || cmd->request == AXIS_REQUEST_DISABLE) {
            stop(AXIS_FAULT_NONE, AXIS_TASK_INTERRUPTED);
            return;
        }
    } else {
        if (disabled) {
            stop(AXIS_FAULT_NONE, AXIS_TASK_IDLE);
            return;
        }
        fb.state = mode;
    }

    axis_fault_t fault = stale ? AXIS_FAULT_TIMEOUT : check_inputs(cmd);
    if (fault) {
        stop(fault, AXIS_TASK_FAILED);
        return;
    }
    // 预装中性占空比，等一个 PWM 顶点后再开桥。每拍主输出都必须与预期一致。
    if (bridge == BRIDGE_OFF) {
        axis_ops.set_pwm(&axis_current_output);
        bridge = PRELOAD;
        return;
    }
    if (bridge == PRELOAD) {
        axis_ops.set_pwm(&axis_current_output);
        axis_ops.set_pwm_state(true);
        if (!axis_ops.read_pwm_state()) {
            const axis_fault_t cause = axis_ops.read_pwm_trip();
            stop(cause ? cause : AXIS_FAULT_PWM_STATE, AXIS_TASK_FAILED);
        } else bridge = ON;
        return;
    }
    if (ticks_left == 0) {
        stop(AXIS_FAULT_NONE, AXIS_TASK_FAILED);
        return;
    }
    if (ticks_left != UINT32_MAX) --ticks_left;

    if (fb.state == AXIS_ENCODER_CALIB) calibrate();
    else if (fb.state == AXIS_OFFLINE_IDENT) identify();
    else control(cmd);
    if (bridge != ON) return;
    if (!isfinite(axis_current_cmd.id) || !isfinite(axis_current_cmd.iq)) {
        stop(AXIS_FAULT_COMMAND, AXIS_TASK_FAILED);
        return;
    }
    // 顶点 k 采样时才装入 k-1 拍的预装值，刚结束的采样区间使用 k-2 拍电压。
    applied_v = axis_current_voltage_v;
    axis_current_loop();
    if (!isfinite(axis_current_voltage_v.d) || !isfinite(axis_current_voltage_v.q)) {
        stop(AXIS_FAULT_CURRENT, AXIS_TASK_FAILED);
        return;
    }
    axis_ops.set_pwm(&axis_current_output);
}

static void update_protection(void)
{
    axis_protection_fb = (axis_protection_fb_t){
        .current = axis_current_fb.current,
        .motor_c = fb.motor_c, .driver_c = fb.driver_c,
        .speed_rad_s = axis_encoder_output.speed_rad_s,
        .winding_c = axis_resistance_output.winding_c,
        .temperature_valid = axis_resistance_output.temperature_valid,
        .driven = bridge == ON,
        .normal_control = fb.state == AXIS_MIT,
    };
    axis_protection_loop();
}

static void observe_resistance(float voltage_q_v)
{
    axis_resistance_fb = (axis_resistance_fb_t){
        .observe = bridge == ON && (fb.state == AXIS_MIT),
        .iq_ref_a = axis_current_cmd.iq,
        .current_a = axis_current_measured_a,
        .voltage_q_v = voltage_q_v,
        .omega_e_rad_s = axis_encoder_output.omega_e_rad_s,
    };
    axis_resistance_loop();
}

static float sampled_vq;
static axis_phase_current_t snapshot_current;
static uint16_t snapshot_angle;
static bool observe_this_tick;

void axis_fast_control(void)
{
    static unsigned previous, age;
    static axis_request_t last_request;
    const unsigned seq = atomic_load_explicit(&published, memory_order_acquire);
    const input_t *in = &inputs[seq & 1u];
    const bool fresh = seq != previous;
    previous = seq;
    if (fresh) age = 0;
    else if (age < SLOW_TIMEOUT_TICKS) ++age;
    const axis_request_t request = last_request == AXIS_REQUEST_NONE ?
        in->cmd.request : AXIS_REQUEST_NONE;
    last_request = in->cmd.request;
    fb.motor_c = in->motor_c;
    fb.driver_c = in->driver_c;

    axis_phase_current_t raw;
    axis_ops.read_current(&raw);
    axis_current_fb.vbus_v = axis_ops.read_vbus();
    axis_ops.read_enc(&axis_encoder_fb);
    if (config_ok && tracking) axis_encoder_loop();
    axis_current_fb.theta_e = axis_encoder_output.theta_e;
    axis_current_fb.omega_e_rad_s = axis_encoder_output.omega_e_rad_s;
    observe_this_tick = false;
    if (fb.state == AXIS_INIT) {
        initialize(raw, fresh);
    } else {
        axis_current_fb.current.ia = raw.ia - fb.current_offset.ia;
        axis_current_fb.current.ib = raw.ib - fb.current_offset.ib;
        axis_current_fb.current.ic = raw.ic - fb.current_offset.ic;
        sampled_vq = applied_v.q;
        if (thermal_started) update_protection();
        const bool was_on = bridge == ON;
        dispatch(in, request, age >= SLOW_TIMEOUT_TICKS);
        // 正常闭环已在控制坐标系中观测。失能和预装期间只按转子角测量。
        if ((fb.state == AXIS_IDLE && !fb.fault_latched) || (bridge != BRIDGE_OFF && !was_on))
            axis_current_observe();
        observe_this_tick = config_ok;
    }
}

// 同一中断内完成。先提交 PWM 与消隐更新，再进行旁路观测和快照发布。
void axis_fast_feedback(void)
{
    if (observe_this_tick) observe_resistance(sampled_vq);

    if (!atomic_load_explicit(&ready, memory_order_acquire)) {
        fb.encoder = axis_encoder_fb;
        fb.position_rad = axis_encoder_output.position_rad;
        fb.speed_rad_s = axis_encoder_output.speed_rad_s;
        fb.vbus_v = axis_current_fb.vbus_v;
        fb.iq_cmd_a = axis_current_cmd.iq;
        snapshot_current = axis_current_fb.current;
        snapshot_angle = axis_encoder_output.theta_e;
        fb.pwm_enabled = axis_ops.read_pwm_state();
        fb.resistance = axis_resistance_output;
        fb.protection = axis_protection_output;
        snapshot = fb;
        atomic_store_explicit(&ready, true, memory_order_release);
    }
}

bool axis_slow_loop(const axis_cmd_t *cmd)
{
    const unsigned next = atomic_load_explicit(&published, memory_order_relaxed) + 1;
    inputs[next & 1u] = (input_t){*cmd, axis_ops.read_motor_temp(), axis_ops.read_driver_temp()};
    atomic_store_explicit(&published, next, memory_order_release);
    // 先发布再取反馈。本拍可能取到此前的快照，下次取得的新快照一定在发布之后。
    if (!atomic_load_explicit(&ready, memory_order_acquire)) return false;
    axis_fb = snapshot;
    // 扫角和静止辨识使用独立控制角。上报始终使用采样同步的编码器电角度。
    axis_fb.iq_measured_a = axis_abc_to_dq(snapshot_current, axis_sincos(snapshot_angle)).q;
    axis_fb.electromagnetic_torque_nm = axis_torque_from_iq(axis_fb.iq_measured_a);
    axis_fb.output_torque_nm = axis_fb.electromagnetic_torque_nm;
    atomic_store_explicit(&ready, false, memory_order_release);
    return true;
}
