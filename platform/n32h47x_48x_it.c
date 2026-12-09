#include "FreeRTOS.h"
#include "task.h"
#include "n32h47x_48x_dma.h"
#include "n32h47x_48x_fdcan.h"

void Platform_RtosFail(void)
{
    __disable_irq();
    while (1) {
        __NOP();
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void)task;
    (void)task_name;
    Platform_RtosFail();
}

void NMI_Handler(void)
{
    while (1) {
        __NOP();
    }
}

void HardFault_Handler(void)
{
    while (1) {
        __NOP();
    }
}

void MemManage_Handler(void)
{
    while (1) {
        __NOP();
    }
}

void BusFault_Handler(void)
{
    while (1) {
        __NOP();
    }
}

void UsageFault_Handler(void)
{
    while (1) {
        __NOP();
    }
}

void DMA1_Channel1_IRQHandler(void)
{
    DMA_ClearFlag(DMA_FLAG_TC1, DMA1);
}

void FDCAN1_INT0_IRQHandler(void)
{
    FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE);
}
