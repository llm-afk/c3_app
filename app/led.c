#include "led.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SYS_LED_OFF,
    SYS_LED_ON,
    SYS_LED_BLINK
} sys_led_state_t;

typedef struct {
    uint16_t ticks;
    bool on;
} led_step_t;

/* A zero duration ends the pattern. */
#define LED_PATTERN(...) (const led_step_t[]){ __VA_ARGS__, {0, 0} }

static const led_step_t *const patterns[] = {
    [SYS_LED_OFF]   = LED_PATTERN({1, 0}),
    [SYS_LED_ON]    = LED_PATTERN({1, 1}),
    [SYS_LED_BLINK] = LED_PATTERN({10, 0}, {10, 1}),
};

static sys_led_state_t current_state = SYS_LED_OFF;
static unsigned step_index;
static uint16_t ticks_left;
static bool output_on;

static void sys_led_tick(void)
{
    if (ticks_left == 0) {
        const led_step_t *pattern = patterns[current_state];
        const led_step_t step = pattern[step_index];
        if (step.on != output_on) {
            if (step.on) {
                Platform_SysLedOps.on();
            } else {
                Platform_SysLedOps.off();
            }
            output_on = step.on;
        }
        ticks_left = step.ticks;
        ++step_index;
        if (pattern[step_index].ticks == 0) {
            step_index = 0;
        }
    }

    --ticks_left;
}

void led_task(void *argument)
{
    (void)argument;
    static const sys_led_state_t led_states[] = {SYS_LED_OFF, SYS_LED_ON, SYS_LED_BLINK};
    const TickType_t period = pdMS_TO_TICKS(10);
    const TickType_t periods_per_state = pdMS_TO_TICKS(10000) / period;
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t periods_in_state = 0;
    unsigned led_state_index = 0;
    while (1)
    {
        sys_led_tick();
        xTaskDelayUntil(&last_wake, period);
        if (++periods_in_state == periods_per_state) {
            periods_in_state = 0;
            led_state_index = (led_state_index + 1u) % (sizeof led_states / sizeof led_states[0]);
            current_state = led_states[led_state_index];
            step_index = 0;
            ticks_left = 0;
        }
    }
}
