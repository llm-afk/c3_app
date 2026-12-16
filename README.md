# C3 App

[PDO](app/host_pdo.c) 直接交互 Axis 的 MIT 指令和反馈，[OD](app/od_table.c) 将 SDO 索引映射到配置变量和系统接口。Axis 只管理 RAM，系统在失能且确认关桥后处理 FlashDB。上电自检通过后为 MIT 失能。故障灯快速闪烁，正常按节点号闪烁，开桥时追加两次短闪。

正式固件通过 CAN FD 交互。启动时保留 RTT 初始化，按需临时添加调试输出。HSS 由探头直接读取 RAM。

## Axis 控制与反馈

主任务每 0.5 ms 调用一次 [sys_loop](app/sys_control.c)。按顺序消费当前命令、检查参数保存资格、交换 Axis 指令和反馈、发布本拍状态、汇总故障。仿真和存储交互测试复用同一入口。

[通信任务](app/com_can.c) 按请求应答。PDO 在临界区整组更新 `axis_cmd.mit` 并读取 `axis_fb`。使能、失能和一次性动作由 `sys_request()` 提交，主任务消费。SDO 可读取 `sys_fb` 和 `axis_fb`。ROM 类对象映射到配置的 RAM 影子，普通写入在 FlashDB 回读通过后才回复成功。其余运行数据和操作状态只在 RAM 中维护。

[任务表](app/main.c) 集中定义静态栈和优先级。CAN 任务从接收队列取帧，连续目标保留最新值，一次性操作由主任务消费。Axis 保留任务结果，系统层只维护操作状态。主任务确认允许保存后通知存储任务，空闲时存储任务阻塞。状态灯收到状态变更通知后切换灯型。

## CAN 交互

默认节点 n 为 1，范围 1～127。标准帧，多字节小端。高频部分采用 MC PDO5，SDO 使用 C3 自己的统一对象字典。

| CAN ID | 长度 | 字段顺序 |
|---|---|---|
| 0x100 + n | 16 | 位置 rad、速度 rad/s、前馈力矩 N·m 各 float32，Kp、Kd 各 uint16，解码乘 0.01 |
| 0x190 + n | 16 或 20 | 位置、速度、估算力矩各 float32，电机、驱动温度各 int16，单位 0.1 °C。故障时追加 uint16 故障码和两字节零填充 |
| 0x600 + n / 0x580 + n | 8 | SDO 请求 / 应答，命令字节、uint16 索引、子索引 0、四字节数据区。升级另见 0x1F50 |

PDO 每帧都更新目标，包括失能时。只读 SDO 可查询状态、温度估算和电流等诊断量。使能和失能保留五个目标量，首次上电为零。使能前应确认或重发目标。**没有通信心跳或断线停机，停止发帧后仍可能持续输出。** 接收队列溢出、非法目标和内部慢环失步仍有独立停机处理。

SDO 读命令 0x40，1/2/4 字节读响应分别为 0x4F/0x4B/0x43，写命令分别为 0x2F/0x2B/0x23。写应答成功 0x60，失败 0x80。动作应答仅表示已提交，动作执行情况按需读回，多个对象可能跨拍。

| 索引 | 访问 | 含义 |
|---|---|---|
| 0x2002 | W u16 | 单选 1 使能 MIT，2 失能并中止任务，4 标零，8 校准，32 辨识，64 清错 |
| 0x2040 | RW u8 | 节点号，重启后切换 |
| 0x2100 | R u16 | 状态字，低四位依次为就绪、PWM 开、MIT 运行、故障，位 13 表示 MIT 或一次性任务运行中 |
| 0x2101～04 | R u8 | 标零、校准、辨识、保存各自的结果。0～5 依次为未执行、执行中、成功、失败、拒绝、中断 |
| 0x2104 / 06 / 08 | W u8 | 写 1 分别触发保存全部、应用并保存辨识结果、重试编码器保存 |
| 0x2105 | R u8 | 系统阶段 |
| 0x2110 | R 4×u8 | Axis 状态、任务类型、任务状态、PWM |
| 0x2111 | R 4×u8 | 最近动作、受理结果、任务错误、系统阶段 |
| 0x2113～16 | R f32 | 母线电压、Iq 指令、Iq 反馈、峰值电流 |
| 0x2117 | R u32 | 当前故障码 |
| 0x2118～1B | R f32 | 成功辨识后的 R、Ld、Lq、磁链，单位 Ω、H、H、Wb |
| 0x211C | R u32 | 成功校准后的电零点低 16 位，位 16、17 为主副方向标志 |
| 0x22xx / 0x23xx | RW | [配置字段](app/od_table.c)，含 0x2200 电流上限、0x2201 调制比、0x2210 力矩上限 |
| 0x2504～08 | R | 活动错误字、锁存错误字、加载与保存失败掩码、参考力矩系数 |
| 0x250A～0D | R u32 | Boot 支持标记、运行包长度、包尾 CRC32、升级状态 |
| 0x2532～33 | R f32 | 有效相电阻、估算绕组温度，结果无效时拒绝读取 |

OD 检查访问权限与宽度，配置字段检查浮点数有限性及节点编码。系统层执行失能、关桥、存储互锁和配置有效性检查。忙时立即拒绝，写入失败回滚。标零和校准成功后自动保存编码器组，辨识结果需显式应用。

上电先加载 FlashDB，再初始化定时器、DMA、编码器和保护。板端主输出维持关闭。约 20 ms 后才用双编码器定圈，约 50 ms 再比对整圈一致性，并核对 PWM 关闭、硬件故障输入、母线电压有效性与两路温度。普通故障清除后重复自检并保留已建立的连续位置。

### Axis 状态与错误字

`axis_fb.state` 保留原协议数值，0 初始化、1 空闲、2 MIT、4 编码器校准、5 离线辨识。正常失能和故障停机均进入 `AXIS_IDLE`。SDO 0x2505 返回 32 位锁存错误字 `fault_latched`，任意位非零即有错误，位号对应 `axis_fault_t`。0x2504 为当前阻止清错的条件，0x2117 和 PDO5 故障扩展保留首故障码。单看 state=1 无法判断是否允许使能。

有锁存错误时禁止使能、标零、校准、辨识、保存和升级。所有恢复路径都保持关桥，通过自检后须重新使能。MIT 五个目标保留。

| 故障 | 恢复条件 |
|---|---|
| 单独的电机或驱动器 NTC 过温 | 两路读数有效且均低于各自阈值减回差后，自动重新自检。默认电机低于 85 °C 且驱动器低于 80 °C |
| 软件过流、编码器异常、NTC 读数无效等 | 排除异常后发送清错请求，重新自检。与过温同时发生时仍须清错 |
| 硬件 Break、PWM 时序或 DMA 异常、配置错误、绕组估温跳闸 | 排除原因后复位，禁止软件清除 |

### 控制时序

主任务通常调用 `axis_slow_loop(&axis_cmd)`。返回 true 表示取到了新一组 `axis_fb`，其中可能反映的是上一拍命令。快环以 20 kHz 在 ADC1 DMA 中断内采样、执行状态机和算法，随后调用 `platform_blanking_update()`。指令双缓冲发布，反馈在被取走前保持整组不变。上电关桥，按慢环节拍采集 100 组相电流，各相原始零偏须在 ±3 A 内。校准完成后必须先看到失能和空请求。上位机通过 [PDO5](app/host_pdo.c) 交互，运控 PDO6 暂未接入。

| 入口 | 行为 |
|---|---|
| `mode = AXIS_MODE_DISABLED` | 普通控制关桥，继续采样。执行一次性任务期间也保持此模式 |
| `AXIS_MODE_MIT` | 关节力矩 = Kp × 位置误差 + Kd × 速度误差 + 前馈。位置为连续角度，单位 rad |
| `request = AXIS_REQUEST_ENCODER_CALIB` | 主编码器正反各扫一机械圈，校验行程、回程及二阶一致性，计算方向、电零点和 64 点误差表 |
| `AXIS_REQUEST_OFFLINE_IDENT` | 空载有运动。固定坐标系测阻和电感，限流加速，零电流指令滑行估算磁链，再减速 |
| `AXIS_REQUEST_DISABLE` | 中止正在执行的任务并关桥。切入控制模式也会中止任务，须重新失能后再启动 |
| `AXIS_REQUEST_CLEAR_FAULT` | 仅在失能且故障条件解除时受理，重新测零偏，不自动使能 |
| `AXIS_REQUEST_ZERO` | 关桥、双编码器有效且关节速度幅值小于 0.05 rad/s 时，将当前主副读数作为机械零点。Axis 只改 RAM，保持电角度零点，系统随后保存 |

- `run_ms` 为本次 MIT的运行时限，0 表示持续。快环连续 10 ms 没有新的慢环发布时停机。该检测不判断外部上位机是否还在更新指令。
- 连续两次请求间须至少一拍慢环为 `NONE`，任务仅从失能受理。检查 `axis_fb.task_status` 和组件输出的 `error`、`result`。主编码器校准成功并确认关桥后更新 `axis_encoder_cfg`，电角度和 PLL 同步使用补偿。关节位置仍用原码增量，副轴方向保持不变。离线辨识只输出结果。系统确认稳定失能后自动保存标零或校准的编码器组。辨识成功后，失能时可以通过 SDO 应用电机模型。
- 校准默认用 0.8 s 的 S 曲线从零升到 20 A，静置 0.25 s 后按 32 电 rad/s 扫描。时长为 `ramp_s + 3 × settle_s + 4π × pole_pairs / scan_rad_s`，任务超时额外留 100 ms。按电机额定能力设置电流、极对数及速度，确保输出端可转动。旧 FlashDB 保留原电流和速度，缺失的斜坡取默认值。30 V 台架实测调制比上限 0.065 只能达到约 15.5 A，验证 20 A 时临时采用 0.12，固件不会自行提高上限。
- [力矩换算](axis/axis_torque.c) 使用同一张电流峰值与关节力矩表双向插值，负值按奇对称计算，超出末点按末段斜率外推。最多 16 点，从原点起两列均须严格递增。当前 0、10、50、100 A 对应 0、31.5、157.5、315 N·m，全表暂用 3.15 N·m/A。该值未经测功机标定。0x2508 显示 1 A 对应的参考系数。极对数、减速比和辨识磁链不再直接改变换算表。
- MIT 同时受力矩上限、电流圆和电流斜率约束。上报使用采样同步的相电流和编码器电角度，所有状态持续更新估算力矩。

### 主编码器误差表

正反扫共用 256 个给定机械角区间，去均值后保留 1～16 阶，在返回静置段分拍投影、重建 64 点。20 kHz 时静置时间至少 76.8 ms。校准取消、失败或关桥异常时保留原配置。

`axis_encoder_cfg.table` 包含长度、原点和 64 个有符号 16 位误差值，每单位等于 1/64 机械码。表数据 128 字节，含元数据 132 字节。方向对齐后减去表原点，按高 6 位选区间，低 10 位做环形线性插值。电角度和 PLL 共用修正角，关节位置仍按原码累计。

失能后由系统自动保存 `PARAM_ENCODER` 可一次保存零位、方向和整张表。兼容旧 28 字节和 36 字节记录，表长为 0 时沿用原二阶系数；二阶系数也为零时不补偿。重新校准成功后才切换到查表。

### 保护与诊断

`axis_fb.fault` 记录首因，`fault_latched` 记录同一轮锁存位，`fault_active` 标识仍阻止清除的条件。保护停机直接由平台和快环执行。主任务将首份故障反馈保存在 `sys_fault_status.last_trip`，记录累计次数和参数存储错误。状态灯正常失能时灭、开桥时亮、故障或存储告警时闪。算法失败单独反馈。硬件刹车、消隐时序或 DMA 故障、配置错误和绕组温度锁存需排查原因后复位。

`axis_resistance` 在 MIT 下被动观测同极性的 A-B-A 电流平台。近静止窗口至少 40 ms，转动时要求覆盖一机械圈。用限幅后且对齐 PWM 延迟的电压估计扣除反电势及电感项。缺少足够的电流变化时无法测阻。5 个候选取中值，每 100 ms 低通限速，5 s 无更新则旧值失效。只有独立标定绕组和串联电阻、参考温度后才可使用 `temperature_valid` 对应的测温值。

`axis_protection` 逐拍累计相电流平方，独立于测阻是否有效。电机与驱动器 NTC 默认阈值分别为 90 °C、85 °C，回差 5 °C，属于当前软件设置。持续相电流 RMS、绕组热时间常数、堵转工况与电阻测温参数待标定，相关跳闸默认关闭。不能把 50 A 当成持续工作额定值。

### 参数存储

[通用 OD 读写](app/od.c) 按索引二分查找 `ODList`。表项依次登记索引、RAM 地址、长度、访问属性和回调。多个索引可以映射到同一字段并分别设置权限。保存时按 RAM 地址和长度查找唯一键。

[FlashDB 注册表](app/sys_fields.c) 和 [OD](app/od_table.c) 各自按 RAM 字段映射。45 个配置标量使用独立短键，SDO 写单项只保存对应键。1、2 字节为无符号整数，方向限 0 或 1，4 字节为 float32。快环周期由固件时序决定，校准极对数从编码器同步。节点号与硬件过流阈值在重启后应用到外设。启用热模型先写热时间常数，再写额定 RMS 电流，电流为零时关闭。堵转保护先配速度和时间，再设电流。温度保护参数需标定。

编码器补偿表 `et` 和力矩表 `tt` 各保存为完整记录，无 OD 入口。启动先兼容旧结构体记录，再用短键逐项覆盖。仅加载旧记录不会主动重写参数。批量保存依次写入各字段的唯一键。中途掉电时，重启后同组参数可能同时包含新值和旧值。

0x2506、0x2507 分别反馈加载和失败掩码。位 0～9 依次为节点、编码器、Axis、电流环、MIT、校准、辨识、在线测阻、保护、力矩表。加载位表示该组至少有一个参数从存储恢复。

<details>
<summary>45 个标量的 OD 和 FlashDB 对照</summary>

| SDO | 字节 | RAM | FlashDB |
|---|---|---|---|
| 0x2040 | 1 | `node_id` | `id` |
| 0x2200 | 4 | `axis_current_cfg.current_limit_a` | `imax` |
| 0x2201 | 4 | `axis_current_cfg.modulation` | `mod` |
| 0x2202 | 4 | `axis_current_cfg.id_bw_hz` | `dbw` |
| 0x2203 | 4 | `axis_current_cfg.iq_bw_hz` | `qbw` |
| 0x2204 | 4 | `axis_current_cfg.pwm_delay_s` | `delay` |
| 0x2210 | 4 | `axis_mit_cfg.torque_limit_nm` | `tmax` |
| 0x2212 | 4 | `axis_cfg.iq_slew_a_s` | `slew` |
| 0x2213 | 4 | `axis_cfg.hw_overcurrent_a` | `hoc` |
| 0x2220 | 4 | `axis_encoder_calib_cfg.align_current_a` | `cali` |
| 0x2221 | 4 | `axis_encoder_calib_cfg.ramp_s` | `ramp` |
| 0x2222 | 4 | `axis_encoder_calib_cfg.settle_s` | `wait` |
| 0x2223 | 4 | `axis_encoder_calib_cfg.scan_rad_s` | `scan` |
| 0x2230 | 4 | `axis_offline_ident_cfg.current_limit_a` | `idi` |
| 0x2231 | 4 | `axis_offline_ident_cfg.excitation_hz` | `idhz` |
| 0x2250 | 2 | `axis_encoder_cfg.pole_pairs` | `pp` |
| 0x2251 | 4 | `axis_encoder_cfg.gear_ratio` | `gear` |
| 0x2252 | 4 | `axis_encoder_cfg.pll_bw_hz` | `pll` |
| 0x2253 | 2 | `axis_encoder_cfg.pri_teeth` | `pt` |
| 0x2254 | 2 | `axis_encoder_cfg.sec_teeth` | `st` |
| 0x2255 | 1 | `axis_encoder_cfg.pri_reverse` | `pr` |
| 0x2256 | 1 | `axis_encoder_cfg.sec_reverse` | `sr` |
| 0x2257 | 2 | `axis_encoder_cfg.pri_zero` | `pz` |
| 0x2258 | 2 | `axis_encoder_cfg.sec_zero` | `sz` |
| 0x2259 | 2 | `axis_encoder_cfg.electrical_zero` | `ez` |
| 0x225a | 4 | `axis_encoder_cfg.sin2_counts` | `sin2` |
| 0x225b | 4 | `axis_encoder_cfg.cos2_counts` | `cos2` |
| 0x2260 | 4 | `axis_resistance_cfg.min_current_a` | `rmin` |
| 0x2261 | 4 | `axis_resistance_cfg.min_step_a` | `rstep` |
| 0x2262 | 4 | `axis_resistance_cfg.winding_ref_ohm` | `rref` |
| 0x2263 | 4 | `axis_resistance_cfg.reference_c` | `tref` |
| 0x2264 | 4 | `axis_resistance_cfg.series_ohm` | `rser` |
| 0x2270 | 4 | `axis_protection_cfg.motor_trip_c` | `mt` |
| 0x2271 | 4 | `axis_protection_cfg.driver_trip_c` | `dt` |
| 0x2272 | 4 | `axis_protection_cfg.hysteresis_c` | `hyst` |
| 0x2273 | 4 | `axis_protection_cfg.rated_rms_a` | `rms` |
| 0x2274 | 4 | `axis_protection_cfg.thermal_tau_s` | `tau` |
| 0x2275 | 4 | `axis_protection_cfg.stall_current_a` | `si` |
| 0x2276 | 4 | `axis_protection_cfg.stall_speed_rad_s` | `sv` |
| 0x2277 | 4 | `axis_protection_cfg.stall_time_s` | `stime` |
| 0x2278 | 4 | `axis_protection_cfg.winding_trip_c` | `wt` |
| 0x2300 | 4 | `axis_current_cfg.resistance_ohm` | `rs` |
| 0x2301 | 4 | `axis_current_cfg.ld_h` | `ld` |
| 0x2302 | 4 | `axis_current_cfg.lq_h` | `lq` |
| 0x2303 | 4 | `axis_current_cfg.flux_wb` | `flux` |

</details>

1. [主任务](app/main.c) 每拍调用 `sys_params_poll()`，持续核对新反馈。只有连续两拍普通失能、空指令且反馈和硬件均关桥，才允许提交。校准和辨识的模式字段也为失能，必须另看实际状态。
2. `sys_params_request_save(index)` 不排队。未就绪、非失能、保存忙或索引无效时立即返回 false，之后不会自动重试。返回 true 只表示受理。提交后条件变化会在写入前复核失败。调试时可在失能且没有未完成请求时写 `sys_params_status.request` 掩码。现有节点 ID 的 OD 写入在保存请求被拒绝时返回错误并保留原值。
3. `sys_params_task` 接到许可后逐项保存、回读核对，跳过相同值。片内 Flash 编程和擦除入口按分区再次检查许可与关桥状态。片内 Flash 操作可能影响中断响应时间。
4. 写入期间主任务只下发普通失能指令，动作不排队。写完后须先撤回到失能及空请求。确认 `request` 清零并检查 `saved`、`failed`，复位后核对 `loaded` 与实际值。保存全部时依次处理各组，不提供跨组原子提交。

参数区从 0x0806A000 到 0x08080000（不含），共 88 KiB。旧版参数区起始地址保持不变，旧版固件无法读取新短键。首次启动会把原日志区的 3 页初始化为 KV 页，旧日志无法保留。扩容后新写入的键可能落在旧固件无法读取的区域，回退前需恢复对应备份。

[主机回归与台架边界](tests/README.md)

标零和校准成功后，系统只保存编码器组一次。若失能条件丢失或保存失败，RAM 结果仍有效，状态字 bit 10 提示未落盘。失能后可写 0x2108 重试。普通 SDO 写入不同，写失败恢复旧 RAM，核验成功才回复。电机模型写 0x2106，始终使用当前成功的辨识结果。写 0x2104 保存全部只用于显式请求。

### 固件更新

系统升级与参数写入共用失能检查及存储任务。0x1F50 按 56 字节接收数据，核对偏移和回读。接收中禁止控制和普通写入，最后一帧后仍需显式提交整包 CRC32。提交前超时或取消不写请求，提交后保持失能直至重启。旧 Boot 缺少布局标记时禁止暂存写入。

[提交阶段](app/sys_update.c) 校验暂存包后，在 0x08014000 写入 [16 字节请求记录](../common/c3_image.h)，包含包长度、镜像 CRC32、提交标记和记录 CRC32。该记录独占一个 8 KiB 擦除页，复位后由 Boot 直接读取，独立于 FlashDB。Boot 确认运行区已匹配后擦除请求页，搬运中断后凭有效请求重新检查并继续。

### 1.0.3 发布记录

本版用于关桥采样及外设联调。上电后 ATIM1 计数，主输出关闭。电流环和数学库参与编译检查，快环未执行电流控制，也没有开桥命令。

1. 恢复三相双向硬件过流保护，加入由 GTIM9 比较事件和 DMA 驱动的共用消隐窗口。
2. ADC1 DMA 完成中断以 20 kHz 依次调用 `axis_fast_control()`、`platform_blanking_update()` 和 `axis_fast_feedback()`，读取主副编码器已完成的 DMA 缓冲槽，校验 CRC 并更新原码和有效标志。
3. 上电先调用 `sys_params_load()`，再调用 `Peripherals_Init()`。FlashDB 参数表依次为 `node_id`、`axis_encoder_cfg`、`axis_cfg`，保存索引为 0、1、2。缺少记录或长度不符时保留默认值。注册不会自动写入 Flash。
4. FDCAN 中断将标准数据帧送入 FreeRTOS 队列，`com_can_task` 处理 SDO。对象 `0x2040` 以单字节读写节点 ID，范围 1～127。写入由系统层检查失能条件，存储任务核验后才回复成功。复位后使用新地址。
5. `sys_led` 支持常灭、常亮和 10 Hz 错误闪烁。上电默认常灭。

## 三相硬件过流保护

实现集中在 [平台配置](platform/n32h47x_48x_cfg.c)。`Peripherals_Init()` 启动 ATIM1 计数和采样，主输出 MOEN 保持关闭，禁止自动恢复输出。

| 相 | PGA 正、负输出 | 比较器 | 门限 DAC |
| --- | --- | --- | --- |
| A | PGA1 P / N | COMP1 / 2 | DAC1 / 2 |
| B | PGA2 P / N | COMP3 / 4 | DAC5 / 6 |
| C | PGA3 P / N | COMP5 / 6 | DAC7 / 8 |

- **门限**　`init_break_sources()` 在外设初始化时读取 `axis_cfg.hw_overcurrent_a`，默认 130 A。按 2 mΩ、输入分压 1/2、差分增益 16、参考电压 3.3 V 计算，六路 DAC 码均为 2048 + round(130 × 0.002 × 0.5 × 16 × 2048 / 3.3) = 3339。DAC3、4 留给调试。运行中修改 RAM 不会同步更新 DAC。
- **硬件刹车**　六路比较器分别接入 ATIM1 BREAK。GTIM9_OC5 默认低，任一路有效过流输出都能使硬件清除 MOEN，无需等待 CPU。OC5 高时六路同时消隐。
- **每拍提交**　`axis_ops.set_pwm()` 只写入 ATIM1 预装载寄存器并暂存同一组三相 CCR。中断末尾的 `platform_blanking_update()` 消费本次提交并更新消隐。没有新提交时不续期。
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
