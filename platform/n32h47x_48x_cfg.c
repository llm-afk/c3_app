#include "n32h47x_48x_cfg.h"
#include "n32h47x_48x_comp.h"
#include "axis.h"
#include "n32h47x_48x_conf.h"
#include "sys_led.h"
#include "com_can.h"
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

const sys_led_ops_t sys_led_ops = {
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

static uint8_t encoder_read_reg(SPI_Module *spi, GPIO_Module *port, uint16_t pin, uint8_t reg)
{
    const uint32_t reply = encoder_spi_frame(spi, port, pin, 0x11000000u | ((uint32_t)reg << 16));
    const uint8_t value = (uint8_t)(reply >> 8);
    uint8_t crc = value;
    unsigned bits = 8;
    while (bits-- != 0u) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
    }
    return (reply >> 16) == 0 && (uint8_t)(crc ^ 0x55u) == (uint8_t)reply ? value : UINT8_MAX;
}

static uint8_t encoder_configure(SPI_Module *spi, GPIO_Module *port, uint16_t pin)
{
    /* Volatile settings only. Preserve the reserved bit in RAM_HYS[14:8]. */
    const uint8_t hys_high = encoder_read_reg(spi, port, pin, 0x07u);
    if (encoder_spi_frame(spi, port, pin, 0x20240101u) != UINT32_MAX) {
        (void)encoder_spi_frame(spi, port, pin, 0x33190800u);  /* 4Z */
        (void)encoder_spi_frame(spi, port, pin, 0x330D6600u);  /* FW = 0x66 */
        (void)encoder_spi_frame(spi, port, pin, 0x33060000u);  /* RAM_HYS[7:0] = 0 */
        if (hys_high != UINT8_MAX && (hys_high & 0x7Fu) != 0u) {
            (void)encoder_spi_frame(spi, port, pin, 0x33070000u | ((hys_high & 0x80u) << 8));
        }
    }
    (void)encoder_spi_frame(spi, port, pin, 0x20241231u);
    return encoder_read_reg(spi, port, pin, 0x19u);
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
    encoder_main_axis = encoder_configure(SPI1, GPIOB, GPIO_PIN_7);
    encoder_aux_axis = encoder_configure(SPI3, GPIOA, GPIO_PIN_15);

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

static uint8_t encoder_crc_byte(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (unsigned i = 0; i < 8; ++i) {
        crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0x07u : 0u));
    }
    return crc;
}

/* 两路 SPI RX 都用各自 DMA 的通道 5。半传输和全传输各对应一帧。 */
static bool read_encoder_frame(DMA_Module *dma, DMA_ChannelType *channel,
                               const volatile uint16_t rx[4], uint16_t *raw)
{
    const uint32_t events = DMA_FLAG_HT5 | DMA_FLAG_TC5 | DMA_INT_ERR5;
    const uint32_t pending = dma->INTSTS & events;
    if (!pending) return false;

    DMA_ClearFlag(pending, dma);
    if (pending & DMA_INT_ERR5) return false;

    const uint32_t left = channel->TXNUM;
    const unsigned slot = (left == 1u || left == 2u) ? 0u : 2u;
    if (!(pending & (slot == 0u ? DMA_FLAG_HT5 : DMA_FLAG_TC5))) return false;

    const uint16_t hi = rx[slot];
    const uint16_t lo = rx[slot + 1u];
    if (channel->TXNUM != left || (dma->INTSTS & events)) return false;

    /* KTH7115 角度帧依次为 0、角度高字节、角度低字节、CRC。 */
    const uint8_t crc = encoder_crc_byte(encoder_crc_byte(0, (uint8_t)hi), (uint8_t)(lo >> 8));
    if ((hi >> 8) != 0u || (uint8_t)(crc ^ 0x55u) != (uint8_t)lo) return false;

    *raw = (uint16_t)((hi << 8) | (lo >> 8));
    return true;
}

static void read_enc(axis_encoder_fb_t *fb)
{
    static axis_encoder_fb_t last;
    last.pri_valid = read_encoder_frame(DMA2, DMA2_CH5, encoder_main_rx, &last.pri_raw);

    /* 副编码器采样较慢，两帧之间沿用最近一次校验结果。 */
    if (DMA1->INTSTS & (DMA_FLAG_HT5 | DMA_FLAG_TC5 | DMA_INT_ERR5)) {
        last.sec_valid = read_encoder_frame(DMA1, DMA1_CH5, encoder_aux_rx, &last.sec_raw);
    }
    *fb = last;
}

static bool can_fifo_send(com_can_frame_t *frame)
{
    FDCAN_TxHeaderType header = {
        .IdType = FDCAN_STANDARD_ID,
        .ID = frame->can_id,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = (uint32_t)frame->dlc << FDCAN_ELEMENT_DLC_OFFSET,
        .BitRateSwitch = FDCAN_BRS_ON,
        .FDFormat = FDCAN_FD_CAN,
    };
    return FDCAN_AddMsgToTxFifoQ(FDCAN1, &header, frame->data) == SUCCESS;
}

static void can_enable_rx_irq(void)
{
    __DMB();
    NVIC_EnableIRQ(FDCAN1_INT0_IRQn);
}

const com_can_ops_t com_can_ops = {
    .enable_rx_irq = can_enable_rx_irq,
    .send_fifo = can_fifo_send,
};

static void init_fdcan(void)
{
    enum { RX_FIFO_COUNT = 64, TX_FIFO_COUNT = 32 };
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
    /* com_can_task enables the IRQ after creating the RX queue. */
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
    bdtr.Break = TIM_BREAK_IN_ENABLE;
    bdtr.BreakPolarity = TIM_BREAK_POLARITY_HIGH;
    bdtr.AutomaticOutput = TIM_AUTO_OUTPUT_DISABLE;
    bdtr.OSSIState = TIM_OSSI_STATE_ENABLE;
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

/* Phase overcurrent: PGA P/N -> COMP1..6 -> ATIM1 BREAK.
   The six comparators share one active-high blanking signal, GTIM9_OC5. */
#define OCP_SHUNT_OHM        0.002f
#define OCP_INPUT_DIVIDER    0.5f
#define OCP_DIFF_GAIN        16.0f
#define OCP_VREF_V           3.3f

/* Single-ended PGA swing is half the differential swing, centered at midscale. */
#define OCP_CODES_PER_A (OCP_SHUNT_OHM * OCP_INPUT_DIVIDER * OCP_DIFF_GAIN * 2048.0f / OCP_VREF_V)

enum {
    GTIM9_TICKS_PER_US = 200,
    PWM_TICKS = 2 * PWM_HALF_PERIOD_TICKS,
    GTIM9_PERIOD_TICKS = 2 * PWM_TICKS, /* distinguish this crest from the next */
    BLANK_HALF_TICKS = 3 * GTIM9_TICKS_PER_US,
    BLANK_GAP_TICKS = GTIM9_TICKS_PER_US,
    PWM_DEADLINE_TICKS = 4500, /* CC1 at crest + 22.5 us unless rescheduled */
    OC5_FORCE_LOW = 0x80,
    OC5_TOGGLE = 0x60,
    BLANK_EDGE_COUNT = 32
};
_Static_assert(PWM_TICKS == 10000, "Recheck blanking deadlines for new PWM timing");

typedef struct {
    uint32_t cc4, cc5;
} blank_edge_t;

static blank_edge_t edges[BLANK_EDGE_COUNT];
static struct {
    unsigned tail;
    int last_end;        /* signed ticks relative to the next crest */
    bool started;     /* Only the first submission starts DMA. */
} blank;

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

static void init_break_sources(void)
{
    static const DACX channels[] = {DAC1, DAC2, DAC5, DAC6, DAC7, DAC8};
    const float delta = axis_cfg.hw_overcurrent_a * OCP_CODES_PER_A + 0.5f;
    /* Invalid settings select zero current instead of wrapping the 12-bit DAC. */
    const uint16_t threshold_code = 2048u + ((delta >= 1.0f && delta < 2048.0f) ? (uint16_t)delta : 0u);
    DAC_InitType cfg;
    DAC_StructInit(&cfg);
    cfg.DAC_ConnectOnChipPeripheral = ENABLE;
    cfg.DAC_OutputBuffer = ENABLE;
    DAC_ConfigClkPrescaler(DAC12, 119);
    DAC_ConfigClkPrescaler(DAC56, 31);
    DAC_ConfigClkPrescaler(DAC78, 31);
    for (unsigned i = 0; i < sizeof(channels) / sizeof(channels[0]); ++i) {
        DAC_Init(channels[i], &cfg);
        DAC_Enable(channels[i], ENABLE);
        DAC_SetData(channels[i], DAC_ALIGN_R_12BIT, threshold_code);
    }
    DAC_SetHighFrequencyMode(DAC12, DAC_HIGH_FREQ_MODE_BELOW_160M);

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
}

static void init_overcurrent(void)
{
    TIM_TimeBaseInitType timer;
    TIM_InitTimBaseStruct(&timer);
    timer.Period = GTIM9_PERIOD_TICKS - 1;
    timer.Prescaler = 0;
    TIM_InitTimeBase(GTIM9, &timer);
    GTIM9->CCMOD3 = OC5_FORCE_LOW;
    GTIM9->CCEN |= TIM_CCEN_CC4EN | TIM_CCEN_CC5EN;
    TIM_ConfigDma(GTIM9, TIM_DMABASE_CAPCMPDAT4, TIM_DMABURST_LENGTH_2TRANSFERS);
    TIM_SelectInputTrig(GTIM9, TIM_TRIG_SEL_IN_TR0);
    TIM_SelectSlaveMode(GTIM9, TIM_SLAVE_MODE_TRIG);
    TIM_EnableCtrlPwmOutputs(GTIM9, ENABLE);
    init_break_sources();

    /* CH5 toggles OC5. CH4 hits at the same count and loads both next targets. */
    DMA_InitType dma;
    DMA_StructInit(&dma);
    dma.Direction = DMA_DIR_PERIPH_DST;
    dma.CircularMode = DMA_MODE_CIRCULAR;
    dma.MemoryInc = DMA_MEM_INC_ENABLE;
    dma.Priority = DMA_PRIORITY_HIGH;
    dma.BufSize = 2 * BLANK_EDGE_COUNT;
    dma.MemAddr = (uint32_t)edges;
    dma.PeriphAddr = (uint32_t)&GTIM9->DADDR;
    dma.PeriphDataSize = DMA_PERIPH_DATA_WIDTH_WORD;
    dma.MemDataSize = DMA_MEM_DATA_WIDTH_WORD;
    DMA_Init(DMA1_CH6, &dma);
    DMA_RequestRemap(DMA_REMAP_GTIM9_CH4, DMA1_CH6, ENABLE);
    DMA_ClearFlag(DMA_FLAG_GL6, DMA1);
    DMA_ConfigInt(DMA1_CH6, DMA_INT_ERR, ENABLE);
    NVIC_SetPriority(DMA1_Channel6_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_SetPriority(GTIM9_IRQn, IRQ_PRIORITY_ADC_DMA);
    NVIC_EnableIRQ(DMA1_Channel6_IRQn);
    NVIC_EnableIRQ(GTIM9_IRQn);
}

/* DMA error or missing PWM submission. Leave blank.started set so a later
   write_pwm() cannot restart DMA. This path also sets the ATIM1 BREAK flag. */
static void pwm_abort(void)
{
    ATIM1->BKDT &= ~TIM_BKDT_MOEN;
    TIM_GenerateEvent(ATIM1, TIM_EVT_SRC_BREAK);
    TIM_ConfigInt(GTIM9, TIM_INT_CC1, DISABLE);
    TIM_EnableDma(GTIM9, TIM_DMA_CC4, DISABLE);
    DMA_EnableChannel(DMA1_CH6, DISABLE);
    GTIM9->CCMOD3 = OC5_FORCE_LOW;
}

void DMA1_Channel6_IRQHandler(void)
{
    if (DMA1->INTSTS & DMA_INT_ERR6) {
        pwm_abort();
        DMA_ClearFlag(DMA_FLAG_GL6, DMA1);
    }
}

void GTIM9_IRQHandler(void)
{
    if (GTIM9->STS & TIM_FLAG_CC1) {
        pwm_abort();
        TIM_ClearFlag(GTIM9, TIM_FLAG_CC1);
    }
}

static inline void sort_pair(int *a, int *b)
{
    if (*a > *b) {
        int tmp = *a;
        *a = *b;
        *b = tmp;
    }
}

/* Absolute target in the two-period timer. Only the outer edges can wrap. */
static inline unsigned edge_time(int tick)
{
    if (tick < 0) return tick + GTIM9_PERIOD_TICKS;
    if (tick >= GTIM9_PERIOD_TICKS) return tick - GTIM9_PERIOD_TICKS;
    return tick;
}

static inline unsigned queue_edge(unsigned tail, unsigned tick)
{
    edges[tail] = (blank_edge_t){tick, tick};
    return (tail + 1u) % BLANK_EDGE_COUNT;
}

/* Retain two toggles only when the unblanked gap reaches BLANK_GAP_TICKS. */
static inline unsigned queue_gap(unsigned tail, int left, int right)
{
    if (right - left >= 2 * BLANK_HALF_TICKS + BLANK_GAP_TICKS) {
        tail = queue_edge(tail, left + BLANK_HALF_TICKS);
        tail = queue_edge(tail, right - BLANK_HALF_TICKS);
    }
    return tail;
}

/* Sorted CCRs give six switching instants around the valley:
   mid-c, mid-b, mid-a, mid+a, mid+b, mid+c. Merge across crests too. */
static void prepare_blanking(int crest, int a, int b, int c)
{
    sort_pair(&a, &b);
    sort_pair(&b, &c);
    sort_pair(&a, &b);
    const int mid = crest + PWM_HALF_PERIOD_TICKS;
    const int start = PWM_HALF_PERIOD_TICKS - c - BLANK_HALF_TICKS;
    unsigned tail = blank.tail;

    if (__builtin_expect(!blank.started, 0)) {
        unsigned first = edge_time(crest + start);
        GTIM9->CCDAT4 = first;
        GTIM9->CCDAT5 = first;
    } else if (start - blank.last_end < BLANK_GAP_TICKS) {
        /* The preceding fall is still queued until at least tick 5200. */
        tail = (tail + BLANK_EDGE_COUNT - 1u) % BLANK_EDGE_COUNT;
    } else {
        tail = queue_edge(tail, edge_time(crest + start));
    }

    /* A narrow spread merges adjacent windows on each side of the valley. */
    if (c - a >= 2 * BLANK_HALF_TICKS + BLANK_GAP_TICKS) {
        tail = queue_gap(tail, mid - c, mid - b);
        tail = queue_gap(tail, mid - b, mid - a);
        tail = queue_gap(tail, mid - a, mid + a);
        tail = queue_gap(tail, mid + a, mid + b);
        tail = queue_gap(tail, mid + b, mid + c);
    } else {
        tail = queue_gap(tail, mid - a, mid + a);
    }
    blank.last_end = -start;
    blank.tail = queue_edge(tail, edge_time(mid + c + BLANK_HALF_TICKS));
}

static inline void start_blanking(void)
{
    /* Arm both requests together after the first targets are in place. */
    GTIM9->STS = ~(uint32_t)(TIM_FLAG_CC1 | TIM_FLAG_CC4);
    DMA1_CH6->CHCFG |= DMA_CHCFG1_CHEN;
    GTIM9->CCMOD3 = OC5_TOGGLE;
    GTIM9->DINTEN |= TIM_DMA_CC4 | TIM_INT_CC1;
    blank.started = true;
}

/* Submit once per crest, including the first submission with the bridge off.
   Publish DMA targets before arming the deadline and writing PWM preloads. */
static void write_pwm(const axis_pwm_duty_t *duty)
{
    const int top = PWM_HALF_PERIOD_TICKS;
    const int a = (int)(duty->duty_a * top + 0.5f);
    const int b = (int)(duty->duty_b * top + 0.5f);
    const int c = (int)(duty->duty_c * top + 0.5f);

    const unsigned next = GTIM9->CNT < PWM_TICKS ? PWM_TICKS : 0u;
    prepare_blanking(next, a, b, c);
    __DMB();
    GTIM9->CCDAT1 = next + PWM_DEADLINE_TICKS;
    if (!blank.started) start_blanking();

    ATIM1->CCDAT3 = a;
    ATIM1->CCDAT2 = b;
    ATIM1->CCDAT1 = c;
}

const axis_ops_t axis_ops = {
    .read_enc = read_enc,
    .write_pwm = write_pwm,
};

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
                            RCC_AHB_PERIPHEN_DAC56 | RCC_AHB_PERIPHEN_DAC78 |
                            RCC_AHB_PERIPHEN_ADC1 | RCC_AHB_PERIPHEN_ADC2 | RCC_AHB_PERIPHEN_ADC3, ENABLE);
    RCC_EnableAHBPeriphClk(RCC_AHB_PERIPHEN_ATIM1 | RCC_AHB_PERIPHEN_DMA1 |
                            RCC_AHB_PERIPHEN_DMA2, ENABLE);
    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_DAC12 | RCC_APB1_PERIPH_DAC34 |
                            RCC_APB1_PERIPH_SPI3 | RCC_APB1_PERIPH_FDCAN1 |
                            RCC_APB1_PERIPH_GTIM1 | RCC_APB1_PERIPH_GTIM2, ENABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_PGA | RCC_APB2_PERIPH_AFIO | RCC_APB2_PERIPH_SPI1 |
                            RCC_APB2_PERIPH_COMP | RCC_APB2_PERIPH_COMPFILT | RCC_APB2_PERIPH_GTIM9, ENABLE);
    init_timers();
    init_pins();
    init_encoder_spi();
    init_encoder_sampling();
    init_fdcan();
    init_debug_dacs();
    init_pga(PGA1, PGA1_CTRL_VPSEL_PA3, PGA1_CTRL_VMSEL_PA2);
    init_pga(PGA2, PGA2_CTRL_VPSEL_PA4, PGA2_CTRL_VMSEL_PA5);
    init_pga(PGA3, PGA3_CTRL_VPSEL_PB0, PGA3_CTRL_VMSEL_PC4);
    init_overcurrent();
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
