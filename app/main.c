#include "platform.h"
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include "led.h"
#include "sys_params.h"

static StaticTask_t led_task_control;
static StackType_t led_task_stack[configMINIMAL_STACK_SIZE];
static StaticTask_t params_task_control;
static StackType_t params_task_stack[512];

int main(void)
{
    SEGGER_RTT_Init();
    sys_params_load();
    Peripherals_Init();
    TaskHandle_t task = xTaskCreateStatic(led_task, "led_task",
                                        sizeof led_task_stack / sizeof led_task_stack[0],
                                        NULL, tskIDLE_PRIORITY + 1u, led_task_stack, &led_task_control);
    configASSERT(task != NULL);
    task = xTaskCreateStatic(sys_params_task, "sys_params_task",
                             sizeof params_task_stack / sizeof params_task_stack[0],
                             NULL, tskIDLE_PRIORITY + 1u, params_task_stack, &params_task_control);
    configASSERT(task != NULL);
    vTaskStartScheduler();
    Platform_RtosFail();
    return 1;
}
