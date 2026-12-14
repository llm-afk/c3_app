# 1.0.3

本版用于关桥采样及外设联调。上电后 ATIM1 计数，主输出关闭。电流环和数学库参与编译检查，快环未执行电流控制，也没有开桥命令。

1. 恢复三相双向硬件过流保护，加入由 GTIM9 比较事件和 DMA 驱动的共用消隐窗口。
2. ADC1 DMA 完成中断以 20 kHz 调用 `axis_fast_loop()`，读取主副编码器已完成的 DMA 缓冲槽，校验 CRC 并更新原码和有效标志。
3. 上电先调用 `sys_params_load()`，再调用 `Peripherals_Init()`。FlashDB 参数表依次为 `node_id`、`axis_encoder_cfg`、`axis_cfg`，保存索引为 0、1、2。缺少记录或长度不符时保留默认值。注册不会自动写入 Flash。
4. FDCAN 中断将标准数据帧送入 FreeRTOS 队列，`com_can_task` 处理 SDO。对象 `0x2040` 以单字节读写节点 ID，范围 1～127。变更后异步请求保存，应答仅确认请求已处理。保存完成并复位后使用新地址。
5. `sys_led` 支持常灭、常亮和 10 Hz 错误闪烁。上电默认常灭。

## 三相硬件过流保护

实现集中在 [平台配置](platform/n32h47x_48x_cfg.c)。`Peripherals_Init()` 启动 ATIM1 计数和采样，主输出 MOEN 保持关闭，禁止自动恢复输出。当前 [axis_fast_loop()](axis/axis.c) 只读取编码器，尚未提交 PWM。

| 相 | PGA 正、负输出 | 比较器 | 门限 DAC |
| --- | --- | --- | --- |
| A | PGA1 P / N | COMP1 / 2 | DAC1 / 2 |
| B | PGA2 P / N | COMP3 / 4 | DAC5 / 6 |
| C | PGA3 P / N | COMP5 / 6 | DAC7 / 8 |

- **门限**　`init_break_sources()` 在外设初始化时读取 `axis_cfg.hw_overcurrent_a`，默认 130 A。按 2 mΩ、输入分压 1/2、差分增益 16、参考电压 3.3 V 计算，六路 DAC 码均为 2048 + round(130 × 0.002 × 0.5 × 16 × 2048 / 3.3) = 3339。DAC3、4 留给调试。运行中修改 RAM 不会同步更新 DAC。
- **硬件刹车**　六路比较器分别接入 ATIM1 BREAK。GTIM9_OC5 默认低，任一路有效过流输出都能使硬件清除 MOEN，无需等待 CPU。OC5 高时六路同时消隐。
- **每拍提交**　第一次调用 `axis_ops.write_pwm()` 时应保持关桥。此后每个 PWM 顶点后提交一次下一周期占空比。函数用同一组三相 CCR 生成消隐边界并写入 ATIM1 预装载寄存器，本身不开桥。
- **窗口生成**　一个 PWM 周期 50 µs，围绕六个比较时刻各取前后 3 µs，合并重叠窗口及间隔小于 1 µs 的窗口，包括跨周期的窗口。GTIM9 以 200 MHz 计数，100 µs 回绕。CH5 在边界翻转 OC5，CH4 同时触发 DMA1_CH6，从 32 项环形缓冲区装入下一对 CH4、CH5 比较值。
- **异常处理**　启动提交后，若未在下一顶点后 22.5 µs 前续交，GTIM9 CH1 中断调用 `pwm_abort()`。DMA1_CH6 传输错误也走此路径。该函数关桥、产生软件 BREAK 并停用消隐 DMA。因此仅凭 BREAK 标志无法区分比较器过流和软件停机。

独立台架固件曾在 90 A d 轴定向期间将门限从 89 A 下调至 88.5 A，首次下调后触发刹车。该记录仅描述当次工况，130 A 动作点尚未实测。

# 1.0.2

1. 将 ATIM1、三路 ADC 和编码器采样统一在 `Peripherals_Init()` 中启动。ATIM1 以 20 kHz 运行，在 PWM 顶点触发三相电流、母线电压和两路 NTC 的 ADC 转换与循环 DMA。PWM 主输出上电保持关闭。
2. 移除六路比较器刹车、门限 DAC 和 GTIM9 消隐配置。DAC3、DAC4 用于调试输出。
3. 配置 SPI1 主编码器和 SPI3 副编码器，片选分别为 PB7 和 PA15。初始化时设置编码器的 4Z 轴组合，采样由同步于 ATIM1 的 GTIM1、GTIM2 和 DMA 驱动，频率分别为 20 kHz 和 1 kHz。
4. 配置 CAN FD、BRS、发送自动重发及发送延迟补偿。收发 FIFO 各 4 项，接收中断仅清除 FIFO0 新消息标志。
5. 移植 FreeRTOS V11.3.0 和 SEGGER RTT。系统 tick 为 2 kHz，ADC DMA、FDCAN 和 RTOS 内核中断优先级分别为 0、2 和 15。PB9 状态灯上电默认关闭，`led_task` 每 10 ms 更新灯态，每 10 秒切换常灭、常亮和闪烁。
6. 增加 `sys_params` 模块。上电从 FlashDB 加载登记参数，运行时可按表下标向 `sys_params_task` 提交保存请求。同一参数的待处理请求可以合并，当前参数表为空。
7. 增加 `sys_log_printf()`，用于向 FlashDB 的 `log` 分区追加格式化文本。具体故障事件及 Flash 擦写时机由后续系统状态管理接入。
8. 将 `.bss` 从 ELF 加载段移除，保留启动时由 `Reset_Handler` 清零的流程。

# 1.0.1

1. 将 App 链接到 168 KiB 的应用分区，地址范围为 `0x08016000` 至 `0x0803FFFF`，同步设置中断向量表地址以配合 Boot 跳转。
2. 增加独立的外设初始化和中断文件。配置 ATIM1、GTIM9、三路 PGA、ADC1～3 和循环 DMA，并配置六路比较器硬件刹车。DMA 采样序列包含三相电流、母线电压和两路 NTC。
3. App 启动后完成外设初始化并进入空循环。ATIM1 计数和 PWM 主输出默认关闭，采样由应用显式启动。
4. 移植 FlashDB 和 FAL，配置 `params` 和 `log` 分区。实机验证 Boot 能跳转到 App，并用临时诊断固件验证 App 写入 `params` 后 Boot 能读回相同数据。
5. Makefile 使用统一脚本生成 `c3_app.bin`，在固件末尾追加构建时间、Git 提交哈希、8 字节预留和 CRC32，共 39 字节。

# 1.0.0

1. 为国民技术 N32H473CEU8 建立独立的 GNU Make 工程。应用入口位于 `app/main.c`，`Driver/` 保留官方 CMSIS、GCC 启动汇编、系统时钟源码和标准外设驱动库。
2. 使用 Arm GCC 为 Cortex-M4F 生成 Thumb-2 指令，启用 FPv4-SP-D16 单精度浮点单元和硬浮点调用约定。C 代码使用 `-O2` 优化，ELF 保留 `-g3` 调试信息。
3. 配置 8 MHz 外部晶振，经二分频和 PLL 50 倍频得到 200 MHz。系统时钟和 AHB 均为 200 MHz，APB1、APB2 均为 100 MHz。开启指令缓存，Flash 读取设置为 4 个等待周期。
4. 在 `c3_app.ld` 中将全部 512 KiB 片上 Flash 分配给应用，地址范围为 `0x08000000` 至 `0x0807FFFF`。中断向量表位于首地址，代码、只读常量和 `.data` 的初值也存放在这段 Flash 中。
5. 将 192 KiB SRAM 划为 188 KiB 应用数据区和顶部 4 KiB 主栈。`.data` 和 `.bss` 位于应用数据区，初始主栈指针为 `0x20030000`，按 8 字节对齐。
6. 复位后，官方 `Reset_Handler` 将 `.data` 初值从 Flash 复制到 SRAM，清零 `.bss`，依次调用 `SystemInit()` 和 `__libc_init_array()`，最后进入 `main()` 的空循环。
7. 构建产物集中在 `build/`。`c3_app.elf` 用于调试，`c3_app.bin` 和 `c3_app.hex` 用于烧录，`c3_app.map` 用于查看各段的地址和占用。
