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
