#include "axis.h"
#include "sys_fault.h"
#include "sys_led.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(expr) do { if (!(expr)) { fprintf(stderr, "line %d: %s state=%d fault=%d task=%d status=%d\n", \
    __LINE__, #expr, axis_fb.state, axis_fb.fault, axis_fb.task, axis_fb.task_status); exit(1); } } while (0)

static float bus = 30, temp = 23, bias = 0.25f;
static bool enabled, bad_encoder, stuck, simulate, locked;
static unsigned starts, writes, off_writes;
static float theta, omega, id, iq;
static axis_pwm_duty_t duty, preload;
static const float dt = 0.00005f;
static void set(bool on)
{
    if (on) {
        CHECK(!enabled && off_writes >= 2);
        ++starts;
    } else {
        off_writes = 0;
        id = iq = omega = 0;
    }
    enabled = on && !stuck;
}
static bool pwm(void) { return enabled; }
static void write_pwm(const axis_pwm_duty_t *p)
{
    CHECK(p->duty_a >= 0 && p->duty_a <= 1 && p->duty_b >= 0 &&
          p->duty_b <= 1 && p->duty_c >= 0 && p->duty_c <= 1);
    if (!enabled) {
        CHECK(p->duty_a == 0.5f && p->duty_b == 0.5f && p->duty_c == 0.5f);
        ++off_writes;
    }
    duty = preload;
    preload = *p;
    ++writes;
}
static float vbus(void) { return bus; }
static float temperature(void) { return temp; }
static float driver_delta;
static float driver_temperature(void) { return temp + driver_delta; }
static int startup_test;
static unsigned sample_index;

static void enc(axis_encoder_fb_t *f)
{
    if (startup_test) {
        // 取自实机首对有效码及 1/2/4 ms 的原码。最初的 CRC 全部正常。
        const unsigned i = sample_index++;
        *f = (axis_encoder_fb_t){22928,31974,true,true};
        if (i < 20) *f = (axis_encoder_fb_t){18428,28075,true,true};
        else if (i < 40) *f = (axis_encoder_fb_t){22149,31366,true,true};
        else if (i < 80) *f = (axis_encoder_fb_t){22799,31886,true,true};
        if (startup_test == 2 && i > 750) f->sec_raw += 2621;
        if (startup_test == 3) f->sec_valid = false;
        return;
    }
    // 模拟主轴反向、副轴正向，原始码跨过 0。
    const float count = theta * 65536.0f / (16 * AXIS_TWO_PI_F);
    *f = (axis_encoder_fb_t){(uint16_t)(1000 - lroundf(count)),
        (uint16_t)(65000 + lroundf(count * 24.0f / 25)), !bad_encoder, true};
}
static void current(axis_phase_current_t *f)
{
    const float a = id * cosf(theta) - iq * sinf(theta);
    const float b = id * sinf(theta) + iq * cosf(theta);
    *f = (axis_phase_current_t){a + bias, -0.5f*a + 0.8660254f*b, -0.5f*a - 0.8660254f*b};
}

static axis_fault_t platform_trip;
static axis_fault_t read_break(void) { return platform_trip; }
const axis_ops_t axis_ops = {enc,current,vbus,temperature,driver_temperature,pwm,set,write_pwm,read_break};

// 独立于控制器的电机参数；从 PWM 重建施加电压，不直接回送辨识结果。
static void plant(void)
{
    if (!enabled) return;
    if (!simulate) return;
    float va = bus * (2*duty.duty_a - duty.duty_b - duty.duty_c) / 3;
    float vb = bus * (duty.duty_b - duty.duty_c) * AXIS_INV_SQRT3_F;
    float ud = va * cosf(theta) + vb * sinf(theta);
    float uq = vb * cosf(theta) - va * sinf(theta);
    float d = id, q = iq;
    id += dt * (ud - 0.052f*d + omega*0.000053f*q) / 0.000042f;
    iq += dt * (uq - 0.052f*q - omega*(0.000042f*d + 0.0056f)) / 0.000053f;
    if (!locked) omega += dt * (3500*iq - 3*omega);
    theta += omega * dt;
}

static void run(unsigned slow_ticks)
{
    for (unsigned k=0; k<slow_ticks; ++k) {
        axis_slow_loop(&axis_cmd);
        sys_fault_update(&axis_fb, 0);
        for (unsigned i=0;i<10;i++) {
            plant();
            axis_fast_loop();
        }
    }
}

static void idle(void)
{
    axis_cmd = (axis_cmd_t){0};
    run(4);
    CHECK(!enabled && !axis_fb.pwm_enabled && axis_fb.state == AXIS_IDLE);
}
static void clear_fault(void)
{
    axis_cmd = (axis_cmd_t){0};
    run(4);
    axis_cmd.request = AXIS_REQUEST_CLEAR_FAULT;
    run(4);
    CHECK(axis_fb.state == AXIS_INIT);
    axis_cmd.request = AXIS_REQUEST_NONE;
    run(110);
    idle();
}

static sys_led_state_t led;
void sys_led_request_state(sys_led_state_t state) { led = state; }

static void test_protection(void)
{
    // 合成门限仅用于测试，退出时恢复初始配置。
    const axis_protection_cfg_t saved = axis_protection_cfg;
    CHECK(!axis_resistance_output.temperature_valid && axis_protection_output.phase_i2t_a2s > 0);
    temp = 95;
    run(10);
    CHECK(axis_fb.fault == AXIS_FAULT_TEMPERATURE && !enabled);
    const unsigned trips = sys_fault_status.trips;
    CHECK(led == SYS_LED_ERR && sys_fault_status.severity == SYS_STOPPED);
    temp = NAN;
    run(6);
    CHECK(axis_fb.fault == AXIS_FAULT_TEMPERATURE && (axis_fb.fault_latched & AXIS_FAULT_BIT(AXIS_FAULT_NTC)));
    temp = 87;
    run(8);
    axis_cmd.request = AXIS_REQUEST_CLEAR_FAULT;
    run(6);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && sys_fault_status.trips == trips);
    temp = 25;
    clear_fault();
    CHECK(!axis_fb.fault_latched && sys_fault_status.last_trip.fault == AXIS_FAULT_TEMPERATURE);
    CHECK(led == SYS_LED_OFF && !sys_fault_status.severity);
    sys_fault_update(&axis_fb, 4);
    CHECK(sys_fault_status.severity == SYS_WARNING && led == SYS_LED_ERR);
    sys_fault_update(&axis_fb, 0);

    axis_protection_cfg.stall_current_a = 3;
    axis_protection_cfg.stall_time_s = 0.05f;
    axis_protection_cfg.stall_speed_rad_s = 0.05f;
    simulate = locked = true;
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit.torque_nm = 4.0f;
    run(40);
    CHECK(enabled && led == SYS_LED_ON);
    run(120);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_STALL);
    axis_protection_cfg = saved;
    clear_fault();

    axis_protection_cfg.rated_rms_a = 2;
    axis_protection_cfg.thermal_tau_s = 0.1f;
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit.torque_nm = 5.0f;
    run(80);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_I2T);
    CHECK(sys_fault_status.last_trip.protection.thermal_load >= 1);
    float dose = axis_fb.protection.phase_i2t_a2s;
    run(510);
    CHECK(axis_fb.protection.thermal_load < 0.2f);
    CHECK(axis_fb.protection.phase_i2t_a2s == dose);
    clear_fault();
    CHECK(axis_fb.protection.phase_i2t_a2s == dose);
    axis_protection_cfg = saved;
    puts("PASS NTC, hysteresis, first cause, LED, stall, I2t and cooling");
}

static void test_resistance(void)
{
    // 锁轴模型提供同极性的 4/9 A 平台，从 axis_cmd 驱动整个通路。
    axis_resistance_cfg.winding_ref_ohm = 0.046f;
    axis_resistance_cfg.reference_c = 20.0f;
    axis_resistance_cfg.series_ohm = 0.002f;
    axis_cmd.mode = AXIS_MODE_MIT;
    for (int k = 0; k < 12; ++k) {
        axis_cmd.mit.torque_nm = (k % 2 == 0 ? 4 : 9);
        run(132);
        CHECK(enabled);
    }
    const axis_resistance_output_t r = axis_fb.resistance;
    printf("Online R=%g T=%g candidates=%u\n", r.effective_ohm, r.winding_c, (unsigned)r.accepted);
    CHECK(r.valid && r.temperature_valid && r.accepted >= 5);
    CHECK(fabsf(r.effective_ohm - 0.052f) < 0.0005f);
    CHECK(fabsf(r.winding_c - (254.5f * 0.05f / 0.046f - 234.5f)) < 2);
    idle();
    run(10020);
    CHECK(!axis_fb.resistance.valid && !axis_fb.resistance.temperature_valid);
    CHECK(axis_fb.resistance.effective_ohm == r.effective_ohm);

    axis_resistance_cfg.winding_ref_ohm = 0;
    axis_cmd.mode = AXIS_MODE_MIT;
    for (int k=0; k<12; ++k) {
        axis_cmd.mit.torque_nm = (k % 2 == 0 ? -4 : -9);
        run(132);
    }
    CHECK(axis_fb.resistance.valid && !axis_fb.resistance.temperature_valid);
    idle();
    puts("PASS locked-rotor model, online R, copper conversion, stale and uncalibrated");
}

static void test_arbitration(void)
{
    unsigned before = starts;
    idle();
    axis_cmd.request = AXIS_REQUEST_ENCODER_CALIB;
    run(6);
    CHECK(enabled && axis_fb.task == AXIS_TASK_ENCODER_CALIB);
    // 未经 NONE 的请求不触发，运行中的第二个任务不排队。
    axis_cmd.request = AXIS_REQUEST_ZERO;
    run(6);
    CHECK(enabled && axis_fb.task_status == AXIS_TASK_RUNNING);
    axis_cmd.request = AXIS_REQUEST_NONE;
    run(2);
    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    run(6);
    CHECK(enabled && axis_fb.task == AXIS_TASK_ENCODER_CALIB && starts == before+1);
    axis_cmd = (axis_cmd_t){.mode = AXIS_MODE_MIT};
    run(20);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    CHECK(!axis_encoder_calib_cmd.run && !axis_offline_ident_cmd.run);
    CHECK(!axis_current_cmd.id && !axis_current_cmd.iq && starts == before+1);
    idle();

    // 互切不能延长单次运行时限。停止后保持同一模式不能自动重启。
    axis_cmd = (axis_cmd_t){.mode = AXIS_MODE_MIT, .run_ms = 8};
    run(10);
    CHECK(enabled && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    axis_cmd = (axis_cmd_t){.mode = AXIS_MODE_MIT, .run_ms = 500};
    run(4);
    CHECK(enabled && axis_fb.state == AXIS_MIT);
    run(10);
    CHECK(!enabled && axis_fb.state == AXIS_IDLE && starts == before+2);
    axis_cmd.mode = AXIS_MODE_MIT;
    run(10);
    CHECK(!enabled);
    idle();

    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    run(6);
    CHECK(enabled);
    axis_cmd.request = AXIS_REQUEST_NONE;
    run(2);
    axis_cmd.request = AXIS_REQUEST_DISABLE;
    run(6);
    CHECK(!enabled && !axis_offline_ident_cmd.run);
    CHECK(axis_fb.task == AXIS_TASK_OFFLINE_IDENT && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    idle();

    // 故障期间保持控制指令，清除请求不得被缓存到之后的失能边沿。
    axis_cmd.mode = AXIS_MODE_MIT;
    run(4);
    CHECK(enabled);
    bad_encoder = true;
    run(6);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_ENCODER);
    bad_encoder = false;
    axis_cmd.request = AXIS_REQUEST_CLEAR_FAULT;
    run(6);
    axis_cmd.mode = AXIS_MODE_DISABLED;
    run(6);
    CHECK(!enabled && (axis_fb.state == AXIS_IDLE && axis_fb.fault_latched));
    CHECK(!axis_fb.fault_active && axis_fb.fault_latched == AXIS_FAULT_BIT(AXIS_FAULT_ENCODER));
    clear_fault();
    CHECK(!axis_fb.fault && !axis_fb.fault_latched && starts == before+4);
    puts("PASS request collision, mode handoff, fixed deadline and explicit rearm");
}

static void test_reset_required(axis_fault_t reason)
{
    if (reason == AXIS_FAULT_CONFIG) axis_current_cfg.current_limit_a = 101;
    axis_cmd.mode = AXIS_MODE_MIT;
    run(5);
    if (reason == AXIS_FAULT_CONFIG) {
        CHECK(!enabled && !starts);
        axis_current_cfg.current_limit_a = 50;
    } else if (reason == AXIS_FAULT_WINDING) {
        CHECK(enabled);
        for (int k=0; k<12 && enabled; ++k) {
            axis_cmd.mit.torque_nm = (k%2 ? 9 : 4);
            run(132);
        }
        CHECK(sys_fault_status.last_trip.resistance.temperature_valid);
        CHECK(sys_fault_status.last_trip.resistance.winding_c >= axis_protection_cfg.winding_trip_c);
        run(10200);
        CHECK(!axis_fb.resistance.temperature_valid);
    } else {
        CHECK(enabled);
        platform_trip = reason;
        run(5);
        platform_trip = AXIS_FAULT_NONE;
    }
    CHECK(!enabled && axis_fb.fault == reason && sys_fault_status.last_trip.fault == reason);
    axis_cmd = (axis_cmd_t){.request = AXIS_REQUEST_CLEAR_FAULT};
    run(120);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && sys_fault_status.severity == SYS_RESET_REQUIRED);
    CHECK(axis_fb.fault_active & AXIS_FAULT_BIT(reason));
    axis_cmd = (axis_cmd_t){.mode = AXIS_MODE_MIT};
    run(15);
    CHECK(!enabled && axis_fb.fault == reason);
    printf("PASS reset required: fault %u resists clear and restart\n", (unsigned)reason);
}

int main(int argc, char **argv)
{
    const axis_torque_cfg_t linear = axis_torque_cfg;
    CHECK(axis_torque_valid());
    for (int i=-240; i<=240; ++i) {
        const float iq = i * .5f;
        CHECK(fabsf(axis_torque_from_iq(iq)-iq)<.0001f);
        CHECK(fabsf(axis_torque_to_iq(iq,120)-iq)<.0001f);
    }
    axis_torque_cfg.points[1].torque_nm=20;
    CHECK(axis_torque_from_iq(-5)==-10 && axis_torque_to_iq(10,10)==5);
    CHECK(axis_torque_to_iq(-6,.5f)==-.5f);
    CHECK(axis_torque_to_iq(axis_torque_from_iq(30),50)==30);
    axis_torque_cfg.points[1].torque_nm=0;
    CHECK(!axis_torque_valid() && !axis_config_valid());
    axis_torque_cfg = linear;
    puts("PASS bidirectional torque LUT, nonuniform nodes, limits and invalid table");
    axis_encoder_cfg.electrical_zero = (uint16_t)-1000;
    if (argc == 2 && (!strcmp(argv[1], "supply") || !strcmp(argv[1], "ntc") || !strcmp(argv[1], "hot"))) {
        const bool hot = !strcmp(argv[1], "hot");
        const bool supply = !strcmp(argv[1], "supply");
        if (supply) bus = 0;
        else temp = hot ? 95 : NAN;
        run(120);
        CHECK(!enabled && !starts && axis_fb.fault_latched);
        CHECK(axis_fb.fault == (supply ? AXIS_FAULT_VBUS : hot ? AXIS_FAULT_TEMPERATURE : AXIS_FAULT_NTC));
        bus = 30;
        temp = 25;
        run(150);
        if (!hot) {
            CHECK(axis_fb.fault_latched && !axis_fb.fault_active);
            clear_fault();
        }
        CHECK(!enabled && !starts && axis_idle(&axis_fb));
        printf("PASS startup %s, self-check and disabled recovery\n", argv[1]);
        return 0;
    }
    if (argc == 2 && !strncmp(argv[1], "boot-", 5)) {
        startup_test = atoi(argv[1]+5);
        run(105);
        CHECK(!enabled && !starts);
        if (startup_test == 1) {
            CHECK(axis_fb.state == AXIS_IDLE);
            CHECK(fabsf(axis_fb.position_rad - .349556f) < .00001f);
            CHECK(fabsf(axis_fb.speed_rad_s)<.01f);
        } else {
            CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && axis_fb.fault == AXIS_FAULT_ENCODER);
            startup_test = 1;
            clear_fault();
            CHECK(fabsf(axis_fb.position_rad - .349556f) < .00001f);
        }
        printf("PASS encoder cold boot %s, settled position and fault recovery\n", argv[1]);
        return 0;
    }
    if (argc == 2) {
        axis_fault_t reason = AXIS_FAULT_NONE;
        if (!strcmp(argv[1], "config")) reason = AXIS_FAULT_CONFIG;
        if (!strcmp(argv[1], "dma")) reason = AXIS_FAULT_PWM_DMA;
        if (!strcmp(argv[1], "deadline")) reason = AXIS_FAULT_PWM_DEADLINE;
        if (!strcmp(argv[1], "window")) reason = AXIS_FAULT_PWM_WINDOW;
        if (!strcmp(argv[1], "winding")) {
            reason = AXIS_FAULT_WINDING;
            // 仅模型给定参考电阻、温度和串联电阻。
            axis_resistance_cfg.winding_ref_ohm = 0.046f;
            axis_resistance_cfg.reference_c = 20;
            axis_resistance_cfg.series_ohm = 0.002f;
            axis_protection_cfg.winding_trip_c = 40;
            simulate = locked = true;
        }
        CHECK(reason != AXIS_FAULT_NONE);
        run(125);
        idle();
        test_reset_required(reason);
        return 0;
    }
    axis_cmd.mode = AXIS_MODE_MIT;
    run(120);
    CHECK(!starts && !enabled && axis_fb.state == AXIS_IDLE);
    CHECK(fabsf(axis_fb.kt_nm_a - 1.0f) < 0.00001f);
    CHECK(axis_fb.current_offset.ia == bias);
    idle();
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit.position_rad = axis_fb.position_rad + 1;
    axis_cmd.mit.kp = 1.0f;
    axis_cmd.mit.kd = 0.5f;
    axis_cmd.mit.speed_rad_s = 2;
    axis_cmd.mit.torque_nm = 1.0f;
    run(12);
    CHECK(enabled && axis_fb.state == AXIS_MIT && fabsf(axis_fb.iq_cmd_a - 3) < 0.001f);
    axis_cmd.mit = (axis_mit_cmd_t){.torque_nm=30};
    run(75);
    CHECK(fabsf(axis_fb.iq_cmd_a - 30) < .001f);
    axis_cmd.mit.torque_nm = 999;
    run(125);
    CHECK(axis_fb.iq_cmd_a == 50 && axis_mit_output.torque_nm == 157.5f);
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit = (axis_mit_cmd_t){0};
    run(130);
    CHECK(axis_fb.state == AXIS_MIT && starts == 1 && fabsf(axis_fb.iq_cmd_a) < 0.001f);
    idle();
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.run_ms = 5;
    run(30);
    CHECK(!enabled && starts == 2);
    idle();
    puts("PASS boot, arming, MIT, Kt, limits, target reset, timeout");
    test_arbitration();

    axis_encoder_cfg.table.length=64;
    axis_encoder_cfg.table.error_q6[13]=123;
    const axis_encoder_table_t saved_table=axis_encoder_cfg.table;
    axis_cmd.request = AXIS_REQUEST_ENCODER_CALIB;
    run(8);
    CHECK(enabled && axis_fb.task_status == AXIS_TASK_RUNNING);
    axis_cmd.request = AXIS_REQUEST_NONE;
    run(3);
    axis_cmd.request = AXIS_REQUEST_DISABLE;
    run(4);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_INTERRUPTED);
    idle();
    axis_cmd.request = AXIS_REQUEST_ENCODER_CALIB;
    run(4500);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    CHECK(axis_encoder_calib_output.error == AXIS_CALIB_TRAVEL_ERROR);
    CHECK(!memcmp(&saved_table,&axis_encoder_cfg.table,sizeof saved_table));
    idle();
    unsigned before = starts;
    axis_cmd.request = AXIS_REQUEST_ENCODER_CALIB;
    for (unsigned k=0;k<16500;k++) {
        run(1);
        if (enabled) {
            const float target = axis_encoder_calib_output.theta_e * (AXIS_TWO_PI_F / 65536.0f);
            theta += remainderf(target - theta, AXIS_TWO_PI_F);
        }
    }
    CHECK(!enabled && starts == before+1 && axis_fb.task_status == AXIS_TASK_SUCCESS);
    CHECK(axis_encoder_calib_output.result.pri_reverse && !axis_encoder_cfg.sec_reverse);
    CHECK(axis_encoder_cfg.table.length==64 && axis_encoder_cfg.table.error_q6[13]!=123);
    CHECK(!memcmp(&axis_encoder_cfg.table,&axis_encoder_calib_output.result.table,sizeof saved_table));
    CHECK(axis_encoder_calib_output.result.electrical_zero == (uint16_t)-1000);
    idle();
    puts("PASS cancel, stalled rotor, one-shot, wrap, direction, electrical zero");

    simulate = true;
    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    // 复现刚校准后的对齐摆动。在最初 20 ms 施加短促的机械扰动。
    run(10);
    for (unsigned k=0; k<30; ++k) {
        omega = k < 15 ? 48 : -48;
        run(1);
    }
    omega = 0;
    run(24000);
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_OK);
    axis_offline_ident_result_t r = axis_offline_ident_output.result;
    printf("Model estimates R=%g Ld=%g Lq=%g flux=%g\n", r.resistance_ohm, r.ld_h, r.lq_h, r.flux_wb);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_SUCCESS);
    CHECK(fabsf(r.resistance_ohm/0.052f - 1) < 0.02f);
    CHECK(fabsf(r.ld_h/0.000042f - 1) < 0.08f && fabsf(r.lq_h/0.000053f - 1) < 0.08f);
    CHECK(fabsf(r.flux_wb/0.0056f - 1) < 0.05f);
    idle();
    locked = true;
    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    run(1900);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    simulate = false;
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_NO_SPEED);
    idle();
    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    run(6);
    for (unsigned k=0; k<800; ++k) {
        theta += 0.011f; // 持续 22 电 rad/s，始终不满足静置条件
        run(1);
    }
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED);
    CHECK(axis_offline_ident_output.error == AXIS_IDENT_MOTION);
    idle();
    puts("PASS offline identification and missing back EMF");

    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit = (axis_mit_cmd_t){0};
    run(4);
    enabled = false;
    run(4);
    CHECK(axis_fb.fault == AXIS_FAULT_PWM_STATE);
    clear_fault();
    axis_cmd.mode = AXIS_MODE_MIT;
    run(5);
    bias = 56;
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_CURRENT);
    bias = 0.25f;
    axis_cmd.mode = AXIS_MODE_DISABLED;
    run(150);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_CURRENT && axis_fb.fault_latched);
    clear_fault();
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit.kp = NAN;
    run(5);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_COMMAND);
    clear_fault();
    bus = 0;
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit = (axis_mit_cmd_t){0};
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_VBUS);
    axis_cmd = (axis_cmd_t){.request=AXIS_REQUEST_CLEAR_FAULT};
    run(5);
    CHECK((axis_fb.state == AXIS_IDLE && axis_fb.fault_latched) && !enabled);
    bus = 30;
    clear_fault();
    axis_cmd.request = AXIS_REQUEST_OFFLINE_IDENT;
    run(6);
    bad_encoder = true;
    run(4);
    CHECK(!enabled && axis_fb.task_status == AXIS_TASK_FAILED && axis_fb.fault == AXIS_FAULT_ENCODER);
    bad_encoder = false;
    clear_fault();
    axis_cmd.mode = AXIS_MODE_MIT;
    run(4);
    for (int k=0;k<240;k++) axis_fast_loop();
    run(4);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_TIMEOUT);
    clear_fault();
    stuck = true;
    axis_cmd.mode = AXIS_MODE_MIT;
    axis_cmd.mit = (axis_mit_cmd_t){0};
    run(5);
    CHECK(!enabled && axis_fb.fault == AXIS_FAULT_PWM_STATE);
    stuck = false;
    clear_fault();
    puts("PASS command, bus, encoder, missing heartbeat, PWM faults and recovery");
    test_protection();
    test_resistance();
    test_reset_required(AXIS_FAULT_BREAK);
    return 0;
}
