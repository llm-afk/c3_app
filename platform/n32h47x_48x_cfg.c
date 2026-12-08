#include "n32h47x_48x_cfg.h"
#include "n32h47x_48x_conf.h"

/* DMA rank order: A / bus voltage / NTC1, B / NTC2, C. */
volatile uint16_t analog_adc1[3], analog_adc2[2], analog_adc3[1];

static void init_pins(void)
{
    GPIO_InitType io;
    GPIO_InitStruct(&io);
    io.GPIO_Mode = GPIO_MODE_ANALOG;
    io.GPIO_Pull = GPIO_NO_PULL;
    io.Pin = GPIO_PIN_0 | GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitPeripheral(GPIOA, &io);
    io.Pin = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
    GPIO_InitPeripheral(GPIOB, &io);
    io.Pin = GPIO_PIN_4;
    GPIO_InitPeripheral(GPIOC, &io);

    io.GPIO_Mode = GPIO_MODE_AF_PP;
    io.GPIO_Current = GPIO_DS_2mA;
    io.GPIO_Slew_Rate = GPIO_SLEW_RATE_SLOW;
    io.GPIO_Alternate = GPIO_AF3;
    io.Pin = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitPeripheral(GPIOA, &io);
    io.GPIO_Alternate = GPIO_AF5;
    io.Pin = GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_InitPeripheral(GPIOB, &io);
}

static void init_pga(PGAX pga, PGA_CTRL_VPSEL positive, PGA_CTRL_VMSEL negative)
{
    PGA_InitType cfg;
    PGA_StructInit(&cfg);
    cfg.DiffModeEn = ENABLE;
    cfg.Vpsel = positive;
    cfg.Vmsel = negative;
    cfg.Gain1 = PGA_CTRL_CH1GAIN_8_DIFF_16;
    PGA_Init(pga, &cfg);
    PGA_Enable(pga, PGA_Channel1, ENABLE);
    PGA_Enable(pga, PGA_Channel2, ENABLE);
}

static void init_dacs(void)
{
    static const DACX thresholds[] = {DAC1, DAC2, DAC5, DAC6, DAC7, DAC8};
    DAC_InitType cfg;
    DAC_StructInit(&cfg);
    cfg.DAC_ConnectOnChipPeripheral = ENABLE;
    cfg.DAC_OutputBuffer = ENABLE;
    DAC_ConfigClkPrescaler(DAC12, 119);
    DAC_ConfigClkPrescaler(DAC34, 119);
    DAC_ConfigClkPrescaler(DAC56, 31);
    DAC_ConfigClkPrescaler(DAC78, 31);
    unsigned i = 0;
    while (i < sizeof thresholds / sizeof thresholds[0]) {
        DAC_Init(thresholds[i], &cfg);
        DAC_Enable(thresholds[i], ENABLE);
        DAC_SetData(thresholds[i], DAC_ALIGN_R_12BIT, 3041);
        ++i;
    }

    cfg.DAC_ConnectOnChipPeripheral = DISABLE;
    cfg.DAC_ConnectExternalPin = ENABLE;
    cfg.DAC_TriggerEnable = ENABLE;
    cfg.DAC_Trigger = DAC_Trigger_ATIM1_TRGO;
    DAC_Init(DAC3, &cfg);
    DAC_Init(DAC4, &cfg);
    /* DAC_Init overwrites HFSEL. Apply the APB1 clock range after initialization. */
    DAC_SetHighFrequencyMode(DAC12, DAC_HIGH_FREQ_MODE_BELOW_160M);
    DAC_SetHighFrequencyMode(DAC34, DAC_HIGH_FREQ_MODE_BELOW_160M);
    DAC_Enable(DAC3, ENABLE);
    DAC_Enable(DAC4, ENABLE);
}

static void init_comparator(COMPX comp, COMP_CTRL_INPSEL input, COMP_CTRL_INMSEL threshold,
                            uint32_t timer_route, uint32_t break_source)
{
    COMP_InitType cfg;
    COMP_StructInit(&cfg);
    cfg.InpSel = input;
    cfg.InmSel = threshold;
    cfg.Blking = COMP_CTRL_BLKING_GTIM9_OC5;
    cfg.FilterEn = ENABLE;
    cfg.SampWindow = 4;
    cfg.Threshold = 3;
    cfg.ClkPsc = 15;
    COMP_Init(comp, &cfg);
    COMP_OutToTimEnable(timer_route, ENABLE);
    TIM_BreakInputSourceEnable(ATIM1, break_source, TIM_BREAK_SOURCE_POLARITY_NONINVERT, ENABLE);
    COMP_Enable(comp, ENABLE);
}

static void init_timers(void)
{
    TIM_TimeBaseInitType base;
    TIM_InitTimBaseStruct(&base);
    base.Period = 5000;
    base.CounterMode = TIM_CNT_MODE_CENTER_ALIGN1;
    base.RepetCnt = 0;
    TIM_InitTimeBase(ATIM1, &base);
    TIM_ConfigArPreload(ATIM1, ENABLE);
    OCInitType oc;
    TIM_InitOcStruct(&oc);
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 2500;
    oc.OutputState = TIM_OUTPUT_STATE_ENABLE;
    oc.OutputNState = TIM_OUTPUT_NSTATE_ENABLE;
    TIM_InitOc1(ATIM1, &oc);
    TIM_InitOc2(ATIM1, &oc);
    TIM_InitOc3(ATIM1, &oc);
    TIM_ConfigOc1Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_ConfigOc2Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_ConfigOc3Preload(ATIM1, TIM_OC_PRE_LOAD_ENABLE);
    TIM_SelectOutputTrig2(ATIM1, TIM_TRGO2_SRC_UPDATE);
    TIM_SelectOutputTrig(ATIM1, TIM_TRGO_SRC_UPDATE);
    TIM_BDTRInitType brake;
    TIM_InitBkdtStruct(&brake);
    brake.Break = TIM_BREAK_IN_ENABLE;
    brake.BreakPolarity = TIM_BREAK_POLARITY_HIGH;
    brake.DeadTime = 100;
    TIM_ConfigBkdt(ATIM1, &brake);
    TIM_EnableCtrlPwmOutputs(ATIM1, DISABLE);
    TIM_Enable(ATIM1, DISABLE);
    TIM_GenerateEvent(ATIM1, TIM_EVT_SRC_UPDATE);
    /* UG loads zero into the live repetition counter. Starting up from CNT=0,
       the first crest generates an update, then reloads one to skip each valley. */
    ATIM1->REPCNT = 1;
    TIM_ClearFlag(ATIM1, TIM_FLAG_UPDATE);

    /* One GTIM9 count per ATIM1 count, one full carrier per GTIM9 period. */
    TIM_InitTimBaseStruct(&base);
    base.Period = 9999;
    TIM_InitTimeBase(GTIM9, &base);
    /* Reference manual table 36-4: GTIM9 ITR0 = ATIM1 TRGO. */
    TIM_SelectInputTrig(GTIM9, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM9, TIM_SLAVE_MODE_RESET);
    TIM_ConfigForcedOc5(GTIM9, TIM_FORCED_ACTION_INACTIVE);
    GTIM9->CCEN |= TIM_CCEN_CC5EN;
    TIM_EnableCtrlPwmOutputs(GTIM9, ENABLE);
}

static void init_adc(ADC_Module *adc, const uint8_t *slots, unsigned count)
{
    ADC_InitType cfg;
    ADC_InitStruct(&cfg);
    cfg.WorkMode = ADC_WORKMODE_INDEPENDENT;
    cfg.MultiChEn = count > 1 ? ENABLE : DISABLE;
    cfg.ContinueConvEn = DISABLE;
    cfg.ExtTrigSelect = ADC_EXT_TRIG_REG_CONV_ATIM1_TRGO2;
    cfg.DatAlign = ADC_DAT_ALIGN_R;
    cfg.ChsNumber = count;
    cfg.Resolution = ADC_DATA_RES_12BIT;
    ADC_Init(adc, &cfg);
    ADC_SelectClockMode(adc, ADC_CLOCK_MODE_AHB);
    ADC_EnableCH1PositiveEndConnetPGA_P(adc, ENABLE);
    ADC_EnableCH1NegtiveEndConnetPGA_N(adc, ENABLE);
    ADC_SetChannelSingleDiff(adc, ADC_CH_1, ADC_DIFFERENTIAL_ENDED);
    unsigned slot = 0;
    while (slot < count) {
        ADC_ConfigRegularChannel(adc, slots[slot], slot + 1, ADC_SAMP_TIME_CYCLES_7_5);
        ++slot;
    }
    ADC_SetDMATransferMode(adc, ADC_MULTI_REG_DMA_EACH_ADC);
    ADC_Enable(adc, ENABLE);
    while (!ADC_GetFlagStatus(adc, ADC_FLAG_RDY)) {}
    ADC_CalibrationOperation(adc, ADC_CALIBRATION_SINGLE_MODE);
    while (ADC_GetCalibrationStatus(adc, ADC_CALIBRATION_SINGLE_MODE)) {}
    ADC_CalibrationOperation(adc, ADC_CALIBRATION_DIFF_MODE);
    while (ADC_GetCalibrationStatus(adc, ADC_CALIBRATION_DIFF_MODE)) {}
    ADC_SetRegularTriggerEdge(adc, ADC_REG_TRIG_EXT_RISING);
}

static void init_dma(DMA_ChannelType *channel, uint32_t request, ADC_Module *adc,
                     volatile uint16_t *samples, unsigned count)
{
    DMA_InitType cfg;
    DMA_StructInit(&cfg);
    cfg.PeriphAddr = (uint32_t)&adc->DAT;
    cfg.MemAddr = (uint32_t)samples;
    cfg.BufSize = count;
    cfg.Direction = DMA_DIR_PERIPH_SRC;
    cfg.MemoryInc = DMA_MEM_INC_ENABLE;
    cfg.MemDataSize = DMA_MEM_DATA_WIDTH_HALFWORD;
    cfg.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
    cfg.CircularMode = DMA_MODE_CIRCULAR;
    cfg.Priority = DMA_PRIORITY_VERY_HIGH;
    DMA_Init(channel, &cfg);
    DMA_RequestRemap(request, channel, ENABLE);
}

void Peripherals_Init(void)
{
    static const uint8_t slots1[] = {ADC_CH_1, ADC_CH_3, ADC_CH_12};
    static const uint8_t slots2[] = {ADC_CH_1, ADC_CH_12};
    static const uint8_t slots3[] = {ADC_CH_1};
    RCC_EnableHsi(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_HSIRDF) == RESET) {}
    RCC_ConfigAdc1mClk(RCC_ADC1MCLK_SRC_HSI, RCC_ADC1MCLK_DIV8);
    RCC_ConfigAdcHclk(RCC_ADCHCLK_DIV3);
    RCC_ConfigATimClk(RCC_ATIM_CLKSRC_HCLK);
    RCC_ConfigGTimClk(RCC_GTIM_CLKSRC_SYSCLK);
    RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOB | RCC_AHB_PERIPHEN_GPIOC |
                            RCC_AHB_PERIPHEN_ADC1 | RCC_AHB_PERIPHEN_ADC2 | RCC_AHB_PERIPHEN_ADC3 |
                            RCC_AHB_PERIPHEN_DAC56 | RCC_AHB_PERIPHEN_DAC78, ENABLE);
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_ATIM1 | RCC_AHB_PERIPHEN_DMA1, ENABLE);
    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_DAC12 | RCC_APB1_PERIPH_DAC34, ENABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GTIM9 | RCC_APB2_PERIPH_PGA | RCC_APB2_PERIPH_COMP |
                            RCC_APB2_PERIPH_COMPFILT | RCC_APB2_PERIPH_AFIO, ENABLE);
    init_timers();
    init_pins();
    init_dacs();
    init_pga(PGA1, PGA1_CTRL_VPSEL_PA3, PGA1_CTRL_VMSEL_PA2);
    init_pga(PGA2, PGA2_CTRL_VPSEL_PA4, PGA2_CTRL_VMSEL_PA5);
    init_pga(PGA3, PGA3_CTRL_VPSEL_PB0, PGA3_CTRL_VMSEL_PC4);
    init_comparator(COMP1, COMP1_CTRL_INPSEL_PGA1_IOUT_P, COMP1_CTRL_INMSEL_DAC1_IOUT,
                    COMP1_TIM_EN, TIM_BREAK_COMP1);
    init_comparator(COMP2, COMP2_CTRL_INPSEL_PGA1_IOUT_N, COMP2_CTRL_INMSEL_DAC2_IOUT,
                    COMP2_TIM_EN, TIM_BREAK_COMP2);
    init_comparator(COMP3, COMP3_CTRL_INPSEL_PGA2_IOUT_P, COMP3_CTRL_INMSEL_DAC5_IOUT,
                    COMP3_TIM_EN, TIM_BREAK_COMP3);
    init_comparator(COMP4, COMP4_CTRL_INPSEL_PGA2_IOUT_N, COMP4_CTRL_INMSEL_DAC6_IOUT,
                    COMP4_TIM_EN, TIM_BREAK_COMP4);
    init_comparator(COMP5, COMP5_CTRL_INPSEL_PGA3_IOUT_P, COMP5_CTRL_INMSEL_DAC7_IOUT,
                    COMP5_TIM_EN, TIM_BREAK_COMP5);
    init_comparator(COMP6, COMP6_CTRL_INPSEL_PGA3_IOUT_N, COMP6_CTRL_INMSEL_DAC8_IOUT,
                    COMP6_TIM_EN, TIM_BREAK_COMP6);
    init_adc(ADC1, slots1, sizeof slots1);
    init_adc(ADC2, slots2, sizeof slots2);
    init_adc(ADC3, slots3, sizeof slots3);
    init_dma(DMA1_CH1, DMA_REMAP_ADC1, ADC1, analog_adc1, sizeof slots1);
    init_dma(DMA1_CH2, DMA_REMAP_ADC2, ADC2, analog_adc2, sizeof slots2);
    init_dma(DMA1_CH3, DMA_REMAP_ADC3, ADC3, analog_adc3, sizeof slots3);
    DMA_ClearFlag(DMA_FLAG_TC1, DMA1);
    DMA_ConfigInt(DMA1_CH1, DMA_INT_TXC, ENABLE);
    DMA_EnableChannel(DMA1_CH1, ENABLE);
    DMA_EnableChannel(DMA1_CH2, ENABLE);
    DMA_EnableChannel(DMA1_CH3, ENABLE);
    TIM_ClearFlag(ATIM1, TIM_FLAG_BREAK);
    NVIC_SetPriority(ATIM1_BRK_IRQn, 1);
    NVIC_EnableIRQ(ATIM1_BRK_IRQn);
    TIM_ConfigInt(ATIM1, TIM_INT_BREAK, ENABLE);
    NVIC_SetPriority(DMA1_Channel1_IRQn, 0);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

void analog_start_sampling(void)
{
    TIM_Enable(GTIM9, ENABLE);
    TIM_Enable(ATIM1, ENABLE);
}
