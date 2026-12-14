#include "n32h47x_48x_cfg.h"
#include "SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include "sys_led.h"
#include "com_can.h"
#include "sys_params.h"

static StaticTask_t sys_led_task_control;
static StackType_t sys_led_task_stack[configMINIMAL_STACK_SIZE];
static StaticTask_t params_task_control;
static StackType_t params_task_stack[512];

static StaticTask_t com_can_task_control;
static StackType_t com_can_task_stack[configMINIMAL_STACK_SIZE];

int main(void)
{
    SEGGER_RTT_Init();
    sys_params_load();
    Peripherals_Init();
    TaskHandle_t task = xTaskCreateStatic(sys_led_task, "sys_led_task",
                                        sizeof sys_led_task_stack / sizeof sys_led_task_stack[0],
                                        NULL, tskIDLE_PRIORITY + 1u, sys_led_task_stack, &sys_led_task_control);
    configASSERT(task != NULL);
    task = xTaskCreateStatic(sys_params_task, "sys_params_task",
                             sizeof params_task_stack / sizeof params_task_stack[0],
                             NULL, tskIDLE_PRIORITY + 1u, params_task_stack, &params_task_control);
    configASSERT(task != NULL);
    task = xTaskCreateStatic(com_can_task, "com_can_task",
                             sizeof(com_can_task_stack) / sizeof(com_can_task_stack[0]),
                             NULL, tskIDLE_PRIORITY + 2u, com_can_task_stack, &com_can_task_control);
    configASSERT(task != NULL);
    vTaskStartScheduler();
    Platform_RtosFail();
    return 1;
}
