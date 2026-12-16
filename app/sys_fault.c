#include "sys_fault.h"
#include "sys_led.h"

sys_fault_status_t sys_fault_status;

void sys_fault_update(const axis_fb_t *fb, uint32_t params_failed)
{
    sys_fault_status_t *s = &sys_fault_status;
    sys_severity_t severity = params_failed ? SYS_WARNING : SYS_OK;
    if (fb->fault_latched) {
        if (s->severity < SYS_STOPPED) {
            s->last_trip = *fb;
            ++s->trips;
        }
        severity = fb->fault_latched & AXIS_RESET_REQUIRED_MASK ? SYS_RESET_REQUIRED : SYS_STOPPED;
    }
    s->severity = severity;
    s->params_failed = params_failed;
    const sys_led_state_t led = severity != SYS_OK ? SYS_LED_ERR : fb->pwm_enabled ? SYS_LED_ON : SYS_LED_OFF;
    static sys_led_state_t last;
    if (last != led) {
        sys_led_request_state(led);
        last = led;
    }
}
