#include "n32h47x_48x_dma.h"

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

#include "n32h47x_48x_tim.h"

volatile uint32_t phase_break_count;
volatile uint32_t phase_break_comp_flags;

void ATIM1_BRK_IRQHandler(void)
{
    if (ATIM1->STS & TIM_FLAG_BREAK)
    {
        /* Latch the first trip until explicit recovery or reset. */
        TIM_ConfigInt(ATIM1, TIM_INT_BREAK, DISABLE);
        phase_break_comp_flags = COMP->INTSTS & 0x3fu;
        ++phase_break_count;
        TIM_ClearFlag(ATIM1, TIM_FLAG_BREAK);
    }
}
