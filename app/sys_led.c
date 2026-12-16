#include "sys_led.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdbool.h>
#include <stdint.h>

#include "com_can.h"

static TaskHandle_t sys_led_handle;
static sys_led_state_t requested_state = SYS_LED_OFF;

void sys_led_request_state(sys_led_state_t state)
{
    if ((unsigned)state > SYS_LED_ERR) return;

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
    sys_led_state_t state = requested_state;
    const unsigned id = com_can_node();
    taskEXIT_CRITICAL();

    unsigned step = 0;
    for (;;) {
        bool on;
        const unsigned ms = sys_led_step(state, id, step, &on);
        if (on != output_on) {
            if (on) sys_led_ops.on();
            else sys_led_ops.off();
            output_on = on;
        }

        uint32_t next;
        if (xTaskNotifyWait(0, 0, &next, pdMS_TO_TICKS(ms)) == pdTRUE) {
            state = (sys_led_state_t)next;
            step = 0;
        } else {
            const unsigned count = state == SYS_LED_ERR ? 2 : 2 * id + (state == SYS_LED_ON ? 4 : 0);
            step = (step + 1) % count;
        }
    }
}
