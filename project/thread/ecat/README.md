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

- TxPDO 回传 remote 与 IMU 的最新快照，均带 `source_seq` 与采样时刻 `sample_tick_us`。
- remote 通过 `zbus_chan_read(K_NO_WAIT)` 每拍取一次，取不到保留上一帧；IMU 由 `modules/imu` 的 1 ms 采样线程维护快照，`FillInputs` 直接 `memcpy`，不再走 zbus。
- RxPDO 只做帧级校验：`magic`、`byte_length==256`、`slot_map_version`、`mcu_boot_id_echo`、OP 状态。
- 校验通过后记录 `accepted_host_session` 与 `command_seq`；掉 OP 或 100 ms 无新帧清除会话。
- **不驱动任何外设**：DeviceOperation、DiagnosticRequest 本版均不执行。
- 底盘：放行时把 `ChassisCommand` 原样发到 CAN 0x200，不放行发零电流帧。
- 达妙：放行时按槽把 `GimbalCommand.torque` 夹到本地 ±10 N·m，MIT `kp=kd=0` 1 kHz 下发；不放行时 `cmd[i] == Normal` 透传力矩、`Enable` 发使能帧、`Disable` 发失能帧、`None` 零力矩；掉线也持续发帧（达妙收帧才回反馈）。

`GetOutputs()` 返回最近一次接收 PDO 快照，`GetInputs()` 返回最近一次回传 PDO 快照。
PDO 与 PDI ISR 之间只在短暂复制期间屏蔽中断，Poll、互斥锁和计算在临界区之外。

故障报告：`ecat fault`、`ecat fault clear`。
