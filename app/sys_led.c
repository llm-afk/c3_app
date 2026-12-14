#include "sys_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t ticks;  /* 1 tick = 10 ms, 0 ends the pattern */
    bool state;
} led_step_t;

#define LED_PATTERN(...) (const led_step_t[]){ __VA_ARGS__, {0, 0} }

static const led_step_t *const patterns[] = {
    [SYS_LED_OFF]   = LED_PATTERN({1, 0}),
    [SYS_LED_ON]    = LED_PATTERN({1, 1}),
    [SYS_LED_ERR]   = LED_PATTERN({5, 1}, {5, 0}),
};

static TaskHandle_t sys_led_handle;
static sys_led_state_t requested_state = SYS_LED_OFF;

void sys_led_request_state(sys_led_state_t state)
{
    if ((unsigned)state >= sizeof(patterns) / sizeof(patterns[0]) || !patterns[state]) {
        return;
    }

    taskENTER_CRITICAL();
    if (state != requested_state) {
        requested_state = state;
        if (sys_led_handle != NULL) {
            xTaskNotify(sys_led_handle, state, eSetValueWithOverwrite);
        }
    }
    taskEXIT_CRITICAL();
}

void sys_led_task(void *argument)
{
    (void)argument;
    bool output_on = false;

    /* Keep requests made before this task first runs. */
    taskENTER_CRITICAL();
    sys_led_handle = xTaskGetCurrentTaskHandle();
    const led_step_t *pattern = patterns[requested_state];
    taskEXIT_CRITICAL();

    const led_step_t *step = pattern;
    for (;;) {
        if (step->state != output_on) {
            if (step->state) {
                sys_led_ops.on();
            } else {
                sys_led_ops.off();
            }
            output_on = step->state;
        }

        /* A single step holds its level until the next request. */
        const TickType_t wait = pattern[1].ticks ? step->ticks * pdMS_TO_TICKS(10) : portMAX_DELAY;
        uint32_t state;
        if (xTaskNotifyWait(0, 0, &state, wait) == pdTRUE) {
            pattern = patterns[state];
            step = pattern;
        } else {
            ++step;
            if (step->ticks == 0) {
                step = pattern;
            }
        }
    }
}
