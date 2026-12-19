# 上位机 EtherCAT PDO 布局与 Bootloader 通讯协议

> 适用工程：`sentinel`（APP） + `bootloader`（Bootloader） ｜ 目标板：`hpm5e31gn1` ｜ PDO 双向固定 **256 B**（`#pragma pack(push, 1)`，小端序）

---

## 1. 总体机制：上位机如何识别当前状态

下位机上电或复位后**必定先进入 Bootloader**，初始化 EtherCAT 从站并等待，**不会超时自动跳转**。只有当上位机建链进入 `OP` 后主动下发指令，下位机才会跳转 APP 或执行固件更新。

无论下位机处于 **Bootloader** 还是 **APP**，TxPDO 前 **10 个字节** 的偏移与语义完全对齐：

| TxPDO 偏移 | 类型 | 字段 | Bootloader 值 | APP 值 |
|---|---|---|---|---|
| `+0` | `uint32_t` | `magic` | `0x544F4F42` (`"BOOT"`) | `0x31424450` (`"PDB1"`) |
| `+4` | `uint32_t` | `feedback_seq` | 递增帧号 | 递增帧号 |
| `+8` | `uint8_t` | `node_mode` | `1` (`Bootloader`) | `2` (`App`) |
| `+9` | `uint8_t` | `boot_state` | 当前持久状态（见下表） | 当前持久状态（通常为 `0=Idle` 或 `7=Confirmed`） |

上位机每次周期读取 TxPDO 时，先检查 `+0 magic` 和 `+8 node_mode`：
- `node_mode == 1`（且 `magic == "BOOT"`）：按 **Bootloader TxPDO / RxPDO** 解析与发送。
- `node_mode == 2`（且 `magic == "PDB1"`）：按 **APP TxPDO / RxPDO** 解析与发送。

---

## 2. 枚举定义

### 2.1 `BootState`（`boot_state`，`uint8_t`）

| 值 | 名称 | 含义 |
|---|---|---|
| `0` | `Idle` | 空闲，正常区有效 |
| `1` | `Receiving` | 正在接收固件到接收区（若刚上电就看到此状态，说明上次接收被打断） |
| `2` | `RxVerified` | 接收区已收齐并校验通过，等待上位机下发 `FlashApp` |
| `3` | `FlashingApp` | 正在通过 `scratch` 交换正常区与接收区（若刚上电看到此状态，说明上次交换被打断，**禁止跳转**，可重发 `FlashApp` 继续恢复） |
| `4` | `Trial` | 交换完成，等待带看门狗试运行跳转（APP 进入 `OP` 后会自动改为 `Confirmed`） |
| `5` | `Reverting` | 正在将旧版写回正常区（通常在启动阶段即完成） |
| `6` | `RolledBack` | 上次新版试运行卡死/看门狗复位，**已自动回退到旧版**（`interrupted` 的 `bit2=1`） |
| `7` | `Confirmed` | 新版 APP 已启动并确认可用 |

### 2.2 `BootError`（`last_error`，`uint8_t`）

| 值 | 名称 | 含义 |
|---|---|---|
| `0` | `None` | 无错误 |
| `1` | `NoValidApp` | 正常区无有效固件（或正在交换/回退中），拒绝跳转 |
| `2` | `FlashError` | Flash 擦写失败 |
| `3` | `SizeInvalid` | 固件总长度非法、分片长度非法或未收齐 |
| `4` | `OffsetMismatch` | `WriteChunk` 偏移未按顺序衔接（必须等于当前 `rx_bytes`） |
| `5` | `CrcMismatch` | 整包 IEEE CRC32 校验不通过 |
| `6` | `InvalidState` | 当前状态不允许执行该命令 |
| `7` | `RevertFailed` | 自动回退旧版失败 |

### 2.3 `BootCmd`（`cmd`，`uint8_t`）

| 值 | 名称 | 作用 |
|---|---|---|
| `0` | `None` | 无命令 |
| `1` | `JumpApp` | 不烧录，校验正常区有效后跳转到 APP（若为 `Trial` 态会开启 5 s 硬件看门狗） |
| `2` | `StartUpdate` | 开始新一次固件接收（需填 `target_size` 与 `target_crc32`） |
| `3` | `WriteChunk` | 写入一段固件分片（需填 `offset`、`len <= 224`、`payload`） |
| `4` | `VerifyRx` | 全部传完后触发下位机回读接收区校验整包 CRC32 |
| `5` | `FlashApp` | 将已校验的新版通过 `scratch` 换入正常区（旧版保留在接收区） |
| `6` | `Abort` | 放弃未完成的接收，回到 `Idle`（仅正常区有效时可用） |

---

## 3. Bootloader 模式 PDO 布局（256 B）

### 3.1 Bootloader TxPDO（下位机 → 上位机，`BootPdoInputs`）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `+0` | 4 | `uint32_t` | `magic` | 固定 `0x544F4F42`（`"BOOT"`） |
| `+4` | 4 | `uint32_t` | `feedback_seq` | 每帧递增 |
| `+8` | 1 | `uint8_t` | `node_mode` | 固定 `1`（`Bootloader`） |
| `+9` | 1 | `uint8_t` | `boot_state` | 当前状态（`BootState`） |
| `+10` | 1 | `uint8_t` | `last_error` | 最近一次命令执行错误码（`BootError`） |
| `+11` | 1 | `uint8_t` | `app_valid` | `1`=正常区可跳转，`0`=不可跳转 |
| `+12` | 4 | `uint32_t` | `ack_cmd_seq` | 最近一次已处理完成的 `cmd_seq` |
| `+16` | 4 | `uint32_t` | `rx_bytes` | 接收区当前已写入字节数 |
| `+20` | 4 | `uint32_t` | `target_size` | 目标固件总字节数 |
| `+24` | 4 | `uint32_t` | `target_crc32` | 目标固件整包 IEEE CRC32 |
| `+28` | 1 | `uint8_t` | `interrupted` | `bit0`=上次接收被打断，`bit1`=上次交换被打断，`bit2`=试运行卡死已回退 |
| `+29` | 227 | `uint8_t[227]` | `reserved` | 保留（0） |

### 3.2 Bootloader RxPDO（上位机 → 下位机，`BootPdoOutputs`）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `+0` | 4 | `uint32_t` | `magic` | 必须填 `0x444D4342`（`"BCMD"`） |
| `+4` | 4 | `uint32_t` | `cmd_seq` | 递增命令号（`!= 0`），下位机**仅在 `cmd_seq` 变化时执行一次** |
| `+8` | 1 | `uint8_t` | `cmd` | 命令类型（`BootCmd`） |
| `+9` | 1 | `uint8_t` | `reserved0` | 填 `0` |
| `+10` | 2 | `uint16_t` | `len` | `WriteChunk` 有效数据长度（`1 ~ 224`） |
| `+12` | 4 | `uint32_t` | `offset` | `WriteChunk` 写入偏移（须严格等于当前 `rx_bytes`） |
| `+16` | 4 | `uint32_t` | `target_size` | `StartUpdate` 目标固件总字节数（最大 320 KiB） |
| `+20` | 4 | `uint32_t` | `target_crc32` | `StartUpdate` 目标固件整包 IEEE CRC32 |
| `+24` | 224 | `uint8_t[224]` | `payload` | 固件二进制分片 |
| `+248` | 8 | `uint8_t[8]` | `reserved1` | 填 `0` |

> **握手机制**：上位机发出命令（`cmd_seq = N`）后，持续轮询 TxPDO 直到 `ack_cmd_seq == N`，再检查 `last_error` 与 `boot_state` / `rx_bytes` 决定发下一条（`cmd_seq = N + 1`）。

---

## 4. APP 模式 PDO 布局（256 B）

### 4.1 APP TxPDO（下位机 → 上位机，`PdoInputs`）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `+0` | 16 | `FeedbackHeader` | `header` | `+0 magic("PDB1")`, `+4 feedback_seq`, `+8 node_mode(2)`, `+9 boot_state`, `+10 reserved(2B)`, `+12 mcu_tick_us` |
| `+16` | 29 | `RemoteFeedback` | `remote` | `+0 source_seq`, `+4 sample_tick_us`, `+8 axis[4]`(`float`), `+24 controls`(`uint32_t`), `+28 status` |
| `+45` | 32 | `ImuFeedback` | `imu` | `+0 source_seq`, `+4 sample_tick_us`, `+8 gyro[3]`(`float`), `+20 accel[3]`(`float`) |
| `+77` | 36 | `DjiMotorFeedback[4]` | `dji_feedback[4]` | 每槽 9 B：`status`(`bool`), `omega`(`float`), `current`(`float`) |
| `+113` | 52 | `GimbalFeedback[4]` | `gimbal_feedback[4]` | 每槽 13 B：`status`(`uint8_t`), `position`(`float`), `omega`(`float`), `torque`(`float`) |
| `+165` | 4 | `uint32_t` | `fw_version` | 固件版本：`(dirty<<24)\|(major<<16)\|(minor<<8)\|patch` |
| `+169` | 4 | `uint32_t` | `git_hash` | Git 8 位短 hash（如 `0xc34231b`） |
| `+173` | 83 | `uint8_t[83]` | `padding` | 补齐 256 B |

其中 `RemoteFeedback::controls`（`uint32_t`，偏移 `+40`）位定义：
- `bit0`~`bit6`：`start1`~`start7`（`0=Off, 1=On`）
- `bit7`~`bit14`：`switch1`~`switch4`（各占 2 bit：`0=Up, 1=Mid, 2=Down`）
- `bit15`~`bit31`：保留

### 4.2 APP RxPDO（上位机 → 下位机，`PdoOutputs`）

| 偏移 | 长度 | 类型 | 字段 | 说明 |
|---|---|---|---|---|
| `+0` | 12 | `CommandHeader` | `header` | `+0 magic("CMC1")`, `+4 byte_length(256)`, `+6 compute_time_us`, `+10 flags(bool)`, **`+11 node_cmd`** |
| `+12` | 8 | `ChassisCommand` | `chassis_command` | `int16_t current[4]` |
| `+20` | 20 | `GimbalCommand` | `gimbal_command` | `float torque[4]`（16 B）+ `uint8_t cmd[4]`（`1=Normal, 2=Enable, 3=Disable, 4=SaveZero`） |
| `+40` | 216 | `uint8_t[216]` | `reserved` | 补齐 256 B |

其中 `CommandHeader::node_cmd`（偏移 `+11`）：
- `0`：正常运行
- `1`：要求下位机停机并软复位进入 Bootloader

---

## 5. 上位机标准通讯流程

### 5.1 正常开机直接跑 APP
1. 上位机扫描 EtherCAT 并切到 `OP`，读取 TxPDO：看到 `node_mode == 1`（Bootloader）且 `app_valid == 1`。
2. （若 `interrupted != 0`，记录日志提示上次有打断/回退）。
3. 上位机下发 `BootCmd::JumpApp`（`cmd_seq = 1`）。
4. Bootloader 跳转正常区，**ECAT 链路短暂断开**；上位机检测到重连且 `node_mode == 2`（`magic == "PDB1"`），切换到 APP 业务控制。

### 5.2 在线升级固件（`zephyr.bin`，无 Bootheader、链接地址 `0x80040000`）
1. **若当前在 APP**：在 APP RxPDO 中置 `header.node_cmd = 1`，下位机软复位回到 Bootloader；上位机等待重连看到 `node_mode == 1`。
2. **开始更新**：计算固件 `total_size` 和标准 IEEE CRC32（`crc32_ieee`），下发 `BootCmd::StartUpdate`，等 `ack_cmd_seq` 确认且 `last_error == 0`。
3. **分片下发**：按顺序每次最多 224 B 下发 `BootCmd::WriteChunk`（`offset` 从 `0` 每次递增 `len`），等 `ack_cmd_seq` 确认。
4. **整包校验**：发完后下发 `BootCmd::VerifyRx`，等 `boot_state == RxVerified`（`2`）。
5. **写入正常区（保留旧版）**：下发 `BootCmd::FlashApp`，等待 `boot_state == Trial`（`4`）。
6. **带看门狗试运行**：下发 `BootCmd::JumpApp`，Bootloader 开启 5 s 硬件看门狗并跳入新版 APP；APP 重连进入 `OP` 后自动写 `Confirmed`（`7`）并停止看门狗复位。
7. **若新版卡死**：5 s 后看门狗复位回到 Bootloader，Bootloader 自动把旧版恢复到正常区；上位机重连后看到 `node_mode == 1`、`boot_state == RolledBack`（`6`）、`interrupted & 0x04`，即可知道新版失败并已安全回退。
