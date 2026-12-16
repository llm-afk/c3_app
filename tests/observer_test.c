#include "axis_resistance.h"
#include "axis_protection.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static const axis_resistance_motor_t motor = {
    .period_s=0.00005f, .nominal_ohm=0.0458f, .ld_h=46.7e-6f,
    .lq_h=48.5e-6f, .flux_wb=0.00525f, .pole_pairs=16,
};

static uint32_t seed = 113;
static float noise(void)
{
    seed = seed*1664525u+1013904223u;
    return (float)(seed >> 8)/16777216.0f-0.5f;
}

// 与电流环分开验证观测器能否拒绝孤立冲击和不可辨识片段。
static void plateau(float ref, float omega, float ohm, unsigned n, bool impulse)
{
    for (unsigned j=0; j<n; j++) {
        const float current = ref + 0.07f*noise();
        const float w = omega + 2*noise();
        axis_resistance_fb=(axis_resistance_fb_t){
            .observe=true, .iq_ref_a=ref, .omega_e_rad_s=w,
            .current_a={0,current},
            .voltage_q_v=current*ohm+copysignf(0.28f,ref)+motor.flux_wb*w+0.005f*noise(),
        };
        if (impulse && j==600) axis_resistance_fb.current_a.q += 16;
        axis_resistance_loop();
    }
}

static void alternate(float ohm, float omega, unsigned ticks)
{
    for (int j=0; j<12; j++) plateau(j%2?9:4,omega,ohm,ticks,false);
}

int main(void)
{
    axis_resistance_init(&motor);
    plateau(10,0,0.05f,50000,false);
    assert(!axis_resistance_output.valid && !axis_resistance_output.accepted);
    for(int k=0;k<18;k++) plateau(k%2?9:4,0,0.05f,1150,true);
    assert(!axis_resistance_output.valid);
    for(int k=0;k<18;k++) plateau(k%2?-9:4,0,0.05f,1150,false);
    assert(!axis_resistance_output.valid);
    axis_resistance_init(&motor);
    alternate(0.05f,120,1600); // 不足一机械圈
    assert(!axis_resistance_output.accepted);
    alternate(0.05f,628,3700);
    assert(axis_resistance_output.valid && fabsf(axis_resistance_output.effective_ohm-.05f)<0.00015f);
    assert(!axis_resistance_output.temperature_valid);
    float before = axis_resistance_output.effective_ohm;
    alternate(0.075f,628,3700);
    float after = axis_resistance_output.effective_ohm;
    assert(after > before && after-before<0.00045f);
    printf("PASS observer: constant bias, impulse, polarity, short travel, full turns and slew %g -> %g\n", before, after);

    axis_protection_init(motor.period_s);
    axis_protection_cfg.winding_trip_c=90;
    axis_protection_fb.winding_c=120;
    for(int j=0;j<20;j++) axis_protection_loop();
    assert(!axis_protection_output.active);
    axis_protection_fb.temperature_valid=true;
    for(int j=0;j<20;j++) axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_WINDING));
    axis_protection_fb.temperature_valid=false;
    axis_protection_fb.winding_c=0;
    for(int j=0;j<20;j++) axis_protection_loop();
    assert(axis_protection_output.active==AXIS_FAULT_BIT(AXIS_FAULT_WINDING));
    puts("PASS stale temperature cannot trip or release winding protection");

    // 将 2 小时模拟时间压缩到本地执行。交替热负荷，不提供有效测阻窗口。
    axis_protection_cfg.winding_trip_c = 0;
    axis_protection_cfg.rated_rms_a = 10;
    axis_protection_cfg.thermal_tau_s = 10;
    axis_protection_init(motor.period_s);
    axis_resistance_init(&motor);
    axis_resistance_fb = (axis_resistance_fb_t){0};
    axis_protection_fb = (axis_protection_fb_t){.motor_c=25, .driver_c=25};
    for (int sec=0;sec<7200;sec++) {
        axis_protection_fb.driven = !(sec%2);
        axis_protection_fb.current = (axis_phase_current_t){5,-2.5f,-2.5f};
        for (int k=0;k<20000;k++) {
            axis_protection_loop();
            axis_resistance_loop();
        }
    }
    assert(fabsf(axis_protection_output.phase_i2t_a2s - 45000.0f) < 0.02f);
    assert(!axis_protection_output.active && !axis_resistance_output.valid);
    assert(fabsf(axis_protection_output.thermal_load - 0.11875f) < 0.001f);
    printf("PASS 144M simulated samples: dose=%.3f A^2 s, thermal load=%g\n",
        axis_protection_output.phase_i2t_a2s, axis_protection_output.thermal_load);
    return 0;
}
