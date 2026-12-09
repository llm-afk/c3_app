#include "n32h47x_48x_cfg.h"
#include "n32h47x_48x_conf.h"
#include "led.h"
#include <stdbool.h>
#include <stddef.h>

/* DMA rank order: A / bus voltage / NTC1, B / NTC2, C. */
volatile uint16_t analog_adc1[3], analog_adc2[2], analog_adc3[1];
volatile uint16_t encoder_main_rx[4], encoder_aux_rx[4];
/* Actual KTH7115 axis register values, or 0xff if readback failed. */
static volatile uint8_t encoder_main_axis, encoder_aux_axis;

static void status_led_on(void)
{
    GPIO_SetBits(GPIOB, GPIO_PIN_9);
}

static void status_led_off(void)
{
    GPIO_ResetBits(GPIOB, GPIO_PIN_9);
}

const sys_led_ops_t Platform_SysLedOps = {
    .on = status_led_on,
    .off = status_led_off,
};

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

    GPIO_ConfigPinRemap(0, 0, GPIO_RMP_SWJ_SWD);

    /* Preload inactive chip selects and turn the LED off before driving the pins. */
    GPIO_SetBits(GPIOB, GPIO_PIN_7);
    GPIO_SetBits(GPIOA, GPIO_PIN_15);
    status_led_off();
    io.GPIO_Mode = GPIO_MODE_OUTPUT_PP;
    io.GPIO_Alternate = GPIO_NO_AF;
    io.Pin = GPIO_PIN_7 | GPIO_PIN_9;
    GPIO_InitPeripheral(GPIOB, &io);
    io.Pin = GPIO_PIN_15;
    GPIO_InitPeripheral(GPIOA, &io);

    io.GPIO_Mode = GPIO_MODE_AF_PP;
    io.GPIO_Alternate = GPIO_AF2;
    io.Pin = GPIO_PIN_3 | GPIO_PIN_5;
    GPIO_InitPeripheral(GPIOB, &io);
    io.GPIO_Alternate = GPIO_AF1;
    io.Pin = GPIO_PIN_10;
    GPIO_InitPeripheral(GPIOC, &io);
    io.GPIO_Alternate = GPIO_AF12;
    io.Pin = GPIO_PIN_1;
    GPIO_InitPeripheral(GPIOA, &io);
    io.GPIO_Alternate = GPIO_AF25;
    io.Pin = GPIO_PIN_13;
    GPIO_InitPeripheral(GPIOC, &io);

    io.GPIO_Mode = GPIO_MODE_INPUT;
    io.GPIO_Pull = GPIO_PULL_DOWN;
    io.GPIO_Alternate = GPIO_AF2;
    io.Pin = GPIO_PIN_4;
    GPIO_InitPeripheral(GPIOB, &io);
    io.GPIO_Alternate = GPIO_AF1;
    io.Pin = GPIO_PIN_11;
    GPIO_InitPeripheral(GPIOC, &io);
    io.GPIO_Pull = GPIO_PULL_UP;
    io.GPIO_Alternate = GPIO_AF26;
    io.Pin = GPIO_PIN_14;
    GPIO_InitPeripheral(GPIOC, &io);
}

static void encoder_spi_delay(unsigned blocks)
{
    while (blocks-- != 0u) {
        __ASM volatile(".rept 32\n\tnop\n\t.endr" ::: "memory");
    }
}

static bool encoder_spi_wait(SPI_Module *spi, uint16_t flag, FlagStatus state)
{
    unsigned timeout = 20000;
    while (SPI_I2S_GetStatus(spi, flag) != state) {
        if (--timeout == 0u) return false;
    }
    return true;
}

static uint32_t encoder_spi_frame(SPI_Module *spi, GPIO_Module *port, uint16_t pin,
                                  uint32_t command)
{
    uint32_t reply = 0;
    bool complete = true;
    GPIO_ResetBits(port, pin);
    encoder_spi_delay(1);
    unsigned bytes = 4;
    while (bytes-- != 0u) {
        if (!encoder_spi_wait(spi, SPI_STS_TE, SET)) {
            complete = false;
            break;
        }
        SPI_I2S_TransmitData(spi, (uint8_t)(command >> 24));
        command <<= 8;
        if (!encoder_spi_wait(spi, SPI_STS_RNE, SET)) {
            complete = false;
            break;
        }
        reply = (reply << 8) | (uint8_t)SPI_I2S_ReceiveData(spi);
    }
    const bool idle = encoder_spi_wait(spi, SPI_STS_BUSY, RESET);
    encoder_spi_delay(1);
    GPIO_SetBits(port, pin);
    encoder_spi_delay(1);
    return complete && idle ? reply : UINT32_MAX;
}

static uint8_t encoder_read_axis(SPI_Module *spi, GPIO_Module *port, uint16_t pin)
{
    const uint32_t reply = encoder_spi_frame(spi, port, pin, 0x11190000u);
    const uint8_t value = (uint8_t)(reply >> 8);
    uint8_t crc = value;
    unsigned bits = 8;
    while (bits-- != 0u) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
    }
    return (reply >> 16) == 0 && (uint8_t)(crc ^ 0x55u) == (uint8_t)reply ? value : UINT8_MAX;
}

static uint8_t encoder_configure_4z(SPI_Module *spi, GPIO_Module *port, uint16_t pin)
{
    uint8_t axis = encoder_read_axis(spi, port, pin);
    if (axis != 0x08u && axis != UINT8_MAX) {
        /* Unlock, write volatile register 0x19, and relock. */
        if (encoder_spi_frame(spi, port, pin, 0x20240101u) != UINT32_MAX) {
            (void)encoder_spi_frame(spi, port, pin, 0x33190800u);
        }
        (void)encoder_spi_frame(spi, port, pin, 0x20241231u);
        axis = encoder_read_axis(spi, port, pin);
    }
    return axis;
}

static void init_encoder_spi(void)
{
    SPI_InitType cfg;
    SPI_InitStruct(&cfg);
    cfg.DataDirection = SPI_DIR_DOUBLELINE_FULLDUPLEX;
    cfg.SpiMode = SPI_MODE_MASTER;
    cfg.DataLen = SPI_DATA_SIZE_8BITS;
    cfg.CLKPOL = SPI_CLKPOL_HIGH;
    cfg.CLKPHA = SPI_CLKPHA_SECOND_EDGE;
    cfg.NSS = SPI_NSS_SOFT;
    cfg.BaudRatePres = SPI_BR_PRESCALER_64;
    cfg.FirstBit = SPI_FB_MSB;
    SPI_Init(SPI1, &cfg);
    SPI_Init(SPI3, &cfg);
    SPI_Enable(SPI1, ENABLE);
    SPI_Enable(SPI3, ENABLE);

    /* Allow at least 20 ms for encoder power-up before the first SPI frame. */
    encoder_spi_delay(SystemCoreClock / (50u * 32u));
    encoder_main_axis = encoder_configure_4z(SPI1, GPIOB, GPIO_PIN_7);
    encoder_aux_axis = encoder_configure_4z(SPI3, GPIOA, GPIO_PIN_15);

    SPI_Enable(SPI1, DISABLE);
    SPI_Enable(SPI3, DISABLE);
    /* Start the 16-bit DMA stream with clean SPI/FIFO state after byte transactions. */
    SPI_I2S_DeInit(SPI1);
    SPI_I2S_DeInit(SPI3);
    cfg.DataLen = SPI_DATA_SIZE_16BITS;
    cfg.BaudRatePres = SPI_BR_PRESCALER_16;
    SPI_Init(SPI1, &cfg);
    SPI_Init(SPI3, &cfg);
    SPI_Enable(SPI1, ENABLE);
    SPI_Enable(SPI3, ENABLE);
}

static void init_encoder_dma(TIM_Module *timer, SPI_Module *spi, GPIO_Module *port,
                             uint32_t clock_divider, const uint16_t compare_ticks[4],
                             uint32_t *cs_pin, DMA_ChannelType *const channels[5],
                             const uint32_t requests[5], volatile uint16_t rx[4])
{
    static uint16_t angle_command;
    const uint32_t destinations[] = {
        (uint32_t)&port->PBC, (uint32_t)&spi->DAT,
        (uint32_t)&spi->DAT, (uint32_t)&port->PBSC,
    };
    DMA_InitType dma;
    DMA_StructInit(&dma);
    dma.Direction = DMA_DIR_PERIPH_DST;
    dma.BufSize = 1;
    dma.CircularMode = DMA_MODE_CIRCULAR;
    dma.Priority = DMA_PRIORITY_MEDIUM;

    unsigned step = 0;
    while (step < sizeof destinations / sizeof destinations[0]) {
        const bool is_cs = step == 0 || step == 3;
        dma.PeriphAddr = destinations[step];
        dma.MemAddr = is_cs ? (uint32_t)cs_pin : (uint32_t)&angle_command;
        dma.PeriphDataSize = is_cs ? DMA_PERIPH_DATA_WIDTH_WORD : DMA_PERIPH_DATA_WIDTH_HALFWORD;
        dma.MemDataSize = is_cs ? DMA_MEM_DATA_WIDTH_WORD : DMA_MEM_DATA_WIDTH_HALFWORD;
        DMA_Init(channels[step], &dma);
        DMA_RequestRemap(requests[step], channels[step], ENABLE);
        DMA_EnableChannel(channels[step], ENABLE);
        ++step;
    }
    dma.Direction = DMA_DIR_PERIPH_SRC;
    dma.PeriphAddr = (uint32_t)&spi->DAT;
    dma.MemAddr = (uint32_t)rx;
    dma.BufSize = 4;
    dma.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_HALFWORD;
    dma.MemDataSize = DMA_MEM_DATA_WIDTH_HALFWORD;
    dma.MemoryInc = DMA_MEM_INC_ENABLE;
    DMA_Init(channels[4], &dma);
    DMA_RequestRemap(requests[4], channels[4], ENABLE);
    DMA_EnableChannel(channels[4], ENABLE);
    SPI_I2S_EnableDma(spi, SPI_I2S_DMA_RX, ENABLE);

    TIM_TimeBaseInitType base;
    TIM_InitTimBaseStruct(&base);
    base.Prescaler = clock_divider - 1;
    base.Period = 9999;
    TIM_InitTimeBase(timer, &base);
    OCInitType oc;
    TIM_InitOcStruct(&oc);
    oc.Pulse = compare_ticks[0];  /* CS low */
    TIM_InitOc1(timer, &oc);
    oc.Pulse = compare_ticks[1];  /* First word */
    TIM_InitOc2(timer, &oc);
    oc.Pulse = compare_ticks[2];  /* Second word */
    TIM_InitOc3(timer, &oc);
    oc.Pulse = compare_ticks[3];  /* CS high */
    TIM_InitOc4(timer, &oc);
    TIM_EnableDma(timer, TIM_DMA_CC1 | TIM_DMA_CC2 | TIM_DMA_CC3 | TIM_DMA_CC4, ENABLE);
}

static void init_encoder_sampling(void)
{
    static uint32_t main_cs_pin = GPIO_PIN_7;
    static uint32_t aux_cs_pin = GPIO_PIN_15;
    static DMA_ChannelType *const main_dma[] = {
        DMA2_CH1, DMA2_CH2, DMA2_CH3, DMA2_CH4, DMA2_CH5,
    };
    static DMA_ChannelType *const aux_dma[] = {
        DMA2_CH6, DMA2_CH7, DMA2_CH8, DMA1_CH4, DMA1_CH5,
    };
    static const uint32_t main_requests[] = {
        DMA_REMAP_GTIM1_CH1, DMA_REMAP_GTIM1_CH2, DMA_REMAP_GTIM1_CH3,
        DMA_REMAP_GTIM1_CH4, DMA_REMAP_SPI1_RX,
    };
    static const uint32_t aux_requests[] = {
        DMA_REMAP_GTIM2_CH1, DMA_REMAP_GTIM2_CH2, DMA_REMAP_GTIM2_CH3,
        DMA_REMAP_GTIM2_CH4, DMA_REMAP_SPI3_I2S3_RX,
    };
    /* GTIM1 runs at 200 MHz and reads at 40.50–47.05 us each PWM period. */
    static const uint16_t main_compare[] = {8100, 8200, 8770, 9410};
    /* GTIM2 runs at 10 MHz and reads at 990.5–997.1 us each millisecond. */
    static const uint16_t aux_compare[] = {9905, 9910, 9939, 9971};
    init_encoder_dma(GTIM1, SPI1, GPIOB, 1, main_compare, &main_cs_pin,
                     main_dma, main_requests, encoder_main_rx);
    init_encoder_dma(GTIM2, SPI3, GPIOA, 20, aux_compare, &aux_cs_pin,
                     aux_dma, aux_requests, encoder_aux_rx);

    /* Reset the main encoder timer at each ATIM1 PWM crest. */
    TIM_SelectInputTrig(GTIM1, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM1, TIM_SLAVE_MODE_RESET);
    /* Start GTIM2 on the first crest and let its 1 ms period run continuously. */
    TIM_SelectInputTrig(GTIM2, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM2, TIM_SLAVE_MODE_TRIG);
}

static void init_fdcan(void)
{
    enum { RX_FIFO_COUNT = 4, TX_FIFO_COUNT = 4 };
    static FDCAN_MsgRamType message_info;
    static uint32_t message_ram[(RX_FIFO_COUNT + TX_FIFO_COUNT) * FDCAN_DATA_BYTES_64];
    FDCAN_InitType cfg = {
        .FrameFormat = FDCAN_FRAME_FD_BRS,
        .Mode = FDCAN_MODE_NORMAL,
        .Prescaler = 2,
        .SyncJumpWidth = 2,
        .TimeSeg1 = 16,
        .TimeSeg2 = 3,
        .DataPrescaler = 1,
        .DataSyncJumpWidth = 1,
        .DataTimeSeg1 = 7,
        .DataTimeSeg2 = 2,
        .MsgRamStrAddr = (uint32_t)message_ram,
        .RxFifo0Size = RX_FIFO_COUNT,
        .RxFifo0DataSize = FDCAN_DATA_BYTES_64,
        .RxFifo1DataSize = FDCAN_DATA_BYTES_8,
        .RxBufferDataSize = FDCAN_DATA_BYTES_8,
        .TxBufferDataSize = FDCAN_DATA_BYTES_64,
        .TxFifoQueueMode = FDCAN_TX_FIFO_MODE,
        .TxFifoQueueSize = TX_FIFO_COUNT,
        .pMsgInfo = &message_info,
        .AutoRetransmission = ENABLE,
    };
    if (FDCAN_Init(FDCAN1, &cfg) != SUCCESS) return;

    FDCAN_ConfigFifoWatermark(FDCAN1, FDCAN_RX_FIFO0, 1);
    FDCAN_ConfigRxFifoMode(FDCAN1, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING);
    FDCAN_ConfigTxDelayCompensation(FDCAN1, 4, 4);
    FDCAN_EnableTxDelayCompensation(FDCAN1);
    FDCAN_ClearFlag(FDCAN1, FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE);
    FDCAN_ConfigIntLine(FDCAN1, FDCAN_INT_RX_FIFO0_NEW_MESSAGE, FDCAN_INTERRUPT_LINE0);
    FDCAN_ActivateInt(FDCAN1, FDCAN_INT_RX_FIFO0_NEW_MESSAGE, 0);
    NVIC_SetPriority(FDCAN1_INT0_IRQn, IRQ_PRIORITY_FDCAN);
    NVIC_EnableIRQ(FDCAN1_INT0_IRQn);
    FDCAN_Start(FDCAN1);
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

static void init_debug_dacs(void)
{
    DAC_InitType cfg;
    DAC_StructInit(&cfg);
    cfg.DAC_OutputBuffer = ENABLE;
    DAC_ConfigClkPrescaler(DAC34, 119);
    cfg.DAC_ConnectOnChipPeripheral = DISABLE;
    cfg.DAC_ConnectExternalPin = ENABLE;
    cfg.DAC_TriggerEnable = ENABLE;
    cfg.DAC_Trigger = DAC_Trigger_ATIM1_TRGO;
    DAC_Init(DAC3, &cfg);
    DAC_Init(DAC4, &cfg);
    /* DAC_Init overwrites HFSEL. Apply the APB1 clock range after initialization. */
    DAC_SetHighFrequencyMode(DAC34, DAC_HIGH_FREQ_MODE_BELOW_160M);
    DAC_Enable(DAC3, ENABLE);
    DAC_Enable(DAC4, ENABLE);
}

static void init_timers(void)
{
    TIM_TimeBaseInitType base;
    TIM_InitTimBaseStruct(&base);
    base.Period = PWM_HALF_PERIOD_TICKS;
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
    TIM_BDTRInitType bdtr;
    TIM_InitBkdtStruct(&bdtr);
    bdtr.DeadTime = 100;
    TIM_ConfigBkdt(ATIM1, &bdtr);
    TIM_EnableCtrlPwmOutputs(ATIM1, DISABLE);
    TIM_Enable(ATIM1, DISABLE);
    TIM_GenerateEvent(ATIM1, TIM_EVT_SRC_UPDATE);
    /* UG loads zero into the live repetition counter. Starting up from CNT=0,
       the first crest generates an update, then reloads one to skip each valley. */
    ATIM1->REPCNT = 1;
    TIM_ClearFlag(ATIM1, TIM_FLAG_UPDATE);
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
    NVIC_SetPriorityGrouping(0u);
    RCC_EnableHsi(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_HSIRDF) == RESET) {}
    RCC_ConfigAdc1mClk(RCC_ADC1MCLK_SRC_HSI, RCC_ADC1MCLK_DIV8);
    RCC_ConfigAdcHclk(RCC_ADCHCLK_DIV3);
    RCC_ConfigATimClk(RCC_ATIM_CLKSRC_HCLK);
    RCC_ConfigGTimClk(RCC_GTIM_CLKSRC_SYSCLK);
    RCC_ConfigFDCANPllClk(RCC_FDCAN_PLLSRC_DIV5);
    RCC_ConfigFDCANClksrc(RCC_FDCAN_CLKSRC_PLL);
    RCC_EnableAHB1PeriphClk(RCC_AHB_PERIPHEN_GPIOA | RCC_AHB_PERIPHEN_GPIOB | RCC_AHB_PERIPHEN_GPIOC |
                            RCC_AHB_PERIPHEN_ADC1 | RCC_AHB_PERIPHEN_ADC2 | RCC_AHB_PERIPHEN_ADC3, ENABLE);
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_ATIM1 | RCC_AHB_PERIPHEN_DMA1 |
                            RCC_AHB_PERIPHEN_DMA2, ENABLE);
    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_DAC34 |
                            RCC_APB1_PERIPH_SPI3 | RCC_APB1_PERIPH_FDCAN1 |
                            RCC_APB1_PERIPH_GTIM1 | RCC_APB1_PERIPH_GTIM2, ENABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_PGA | RCC_APB2_PERIPH_AFIO | RCC_APB2_PERIPH_SPI1, ENABLE);
    init_timers();
    init_pins();
    init_encoder_spi();
    init_encoder_sampling();
    init_fdcan();
    init_debug_dacs();
    init_pga(PGA1, PGA1_CTRL_VPSEL_PA3, PGA1_CTRL_VMSEL_PA2);
    init_pga(PGA2, PGA2_CTRL_VPSEL_PA4, PGA2_CTRL_VMSEL_PA5);
    init_pga(PGA3, PGA3_CTRL_VPSEL_PB0, PGA3_CTRL_VMSEL_PC4);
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
    NVIC_SetPriority(DMA1_Channel1_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_EnableIRQ(DMA1_Channel1_IRQn);

    /* Arm the encoder time base before ATIM1 emits the first PWM crest trigger. */
    TIM_Enable(GTIM1, ENABLE);
    TIM_Enable(ATIM1, ENABLE);
}
