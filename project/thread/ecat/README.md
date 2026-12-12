# HPM5E31 EtherCAT 通信

复用 `E:/Zephyr/zephyr_user` 的 EtherCAT 协议栈、HPM ESC HAL 和 PHY 驱动。
Port0 使用 RTL8201F（MDIO 地址 1），Port1 关闭；SII 使用固件 Flash 只读镜像。线程周期为 1 ms。

## PDO

两方向各 **256 字节**，布局定义见 `pdo_layout.hpp`；遥控逐字段填充，IMU、底盘与达妙电机反馈块按同布局整块复制。
协议说明（给主站看）：`doc/上位机PDO协议说明-2026-12-08.md`。

| 方向（从站视角） | 内容 |
| --- | --- |
| RxPDO，主站 → 下位机 | `PdoOutputs`：`CommandHeader` 23 B + `ChassisCommand` 8 B + `GimbalCommand` 20 B（四槽力矩 + 每槽 cmd）+ 保留 205 B |
| TxPDO，下位机 → 主站 | `PdoInputs`：`FeedbackHeader` 12 B + `RemoteFeedback` 28 B + `ImuFeedback` 32 B + `DjiMotorFeedback[4]` 36 B + `GimbalFeedback[4]` 52 B + 保留 96 B |

数值采用小端，float 为 IEEE 754 binary32。`pdo_layout.hpp` 用 `static_assert` 固定总长 256 与各块偏移。

## 本版能力

- ECAT 线程用 `zbus_chan_read(K_NO_WAIT)` 读取遥控，读取失败时沿用上一次结果。`FillInputs()` 准备遥控、底盘和云台反馈，先调用 `SetInputs()`，再调用 `Poll()`。
- 协议栈每次映射 TxPDO 时，`UpdateInputs()` 从 IMU 采样线程取最近一次完整快照，随后更新帧头。映射回调可能在 PDI、同步中断或线程中执行，不读 SPI、zbus，不等待互斥锁。
- `feedback_seq` 每次映射加一，`mcu_tick_us` 记录映射时刻。判断 IMU 是否有新采样请看 `imu.source_seq`，采样到映射的时间差按 32 位无符号数计算 `mcu_tick_us - imu.sample_tick_us`。首个有效样本前 IMU 块为零。
- 映射次数不代表主站收帧次数或下行命令执行次数。遥控和电机反馈允许跨多次映射复用。
- RxPDO 只做帧级校验：`magic`、`byte_length==256`、`slot_map_version`、`mcu_boot_id_echo`、OP 状态。
- 校验通过后记录 `accepted_host_session` 与 `command_seq`；掉 OP 或 100 ms 无新帧清除会话。
- **不驱动任何外设**：DeviceOperation、DiagnosticRequest 本版均不执行。
- 底盘：放行时把 `ChassisCommand` 原样发到 CAN 0x200，不放行发零电流帧。
- 达妙：放行时按槽把 `GimbalCommand.torque` 夹到本地 ±10 N·m，MIT `kp=kd=0` 1 kHz 下发；不放行时 `cmd[i] == Normal` 透传力矩、`Enable` 发使能帧、`Disable` 发失能帧、`None` 零力矩；掉线也持续发帧（达妙收帧才回反馈）。

`GetOutputs()` 返回线程最近一次接收的 RxPDO 快照。`GetInputs()` 返回最近一次映射的 TxPDO 快照，首次映射前为全零。

故障报告：`ecat fault`、`ecat fault clear`。
