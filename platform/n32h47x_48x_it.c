#include "FreeRTOS.h"
#include "task.h"
#include "n32h47x_48x_dma.h"
#include "n32h47x_48x_fdcan.h"
#include "com_can.h"
#include "axis.h"
#include "n32h47x_48x_cfg.h"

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
    axis_fast_loop();
}

void FDCAN1_INT0_IRQHandler(void)
{
    /* Clear first so a new frame can pend another interrupt during this batch. */
    FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE);
    uint32_t pending = FDCAN_GetRxFifoFillLevel(FDCAN1, FDCAN_RX_FIFO0);
    BaseType_t task_woken = pdFALSE;
    while (pending != 0u) {
        com_can_frame_t frame = {0};
        FDCAN_RxHeaderType header;
        (void)FDCAN_GetRxMsg(FDCAN1, FDCAN_RX_FIFO0, &header, frame.data);
        if (header.IdType == FDCAN_STANDARD_ID && header.RxFrameType == FDCAN_DATA_FRAME) {
            frame.can_id = (uint16_t)header.ID;
            frame.dlc = (uint8_t)(header.DataLength >> FDCAN_ELEMENT_DLC_OFFSET);
            (void)xQueueSendFromISR(com_can_rx_queue, &frame, &task_woken);
        }
        --pending;
    }
    portYIELD_FROM_ISR(task_woken);
}
