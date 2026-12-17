# Sentinel EtherCAT Bootloader 规划

> 日期：2026-12-17 ｜ 目标平台：`hpm5e31gn1` ｜ 状态：设计规划（未实施）

---

## 1. 核心需求与设计目标

1. **双固件区隔离**：
   - **正常区（App Slot）**：存放当前可运行的业务固件，XIP 原地执行。
   - **接收区（Rx / Staging Slot）**：专门接收上位机通过 EtherCAT 下发的固件。接收期间不动正常区，确保传一半断电/重启时正常区依然完好。
2. **接收后强制校验**：
   - 接收区收齐固件后，必须对**头部魔数、固件长度、整包校验和（CRC32 / SHA-256）**做完整回读校验；未通过校验绝不擦写正常区。
3. **写固件可重启 + 持久化状态**：
   - 在片内/片外 Flash 划分独立状态区（双页 Ping-Pong），实时记录当前处于 `接收中`、`已校验`、`写入正常区中` 等状态。
   - 烧录过程中随时断电或重启，再次进入 Bootloader 时读取状态即可知道**上一次烧录是否被打断、打断在哪个阶段**，并据此决定是否允许跳转或继续恢复。
4. **上位机明确识别当前运行阶段（Bootloader vs APP）**：
   - Bootloader 和 APP 都会初始化 EtherCAT，上位机通过状态寄存器/对象字典一眼区分当前连上的是 **Bootloader** 还是 **正常 APP**，以及上次烧录状态。
5. **跳转与烧录完全由上位机决策**：
   - 每次上电/复位先进入 Bootloader 并初始化 EtherCAT 等待；上位机下发“不烧录 / 跳转”才校验并跳入正常区；上位机下发“烧录”才进入接收与更新流程。

---

## 2. 硬件与 Flash 分区规划（基于 `hpm5e31gn1`）

`hpm5e31gn1` 主 Flash（`flash0 @ 0x80000000`）总容量 **1024 KiB**，擦除粒度 **4 KiB**；当前业务 APP 体积约 **178 KiB**，按预留增长空间每区按 **320 KiB** 规划：

| 分区 | 起始地址 | 大小 | 用途 |
|---|---|---:|---|
| **Bootloader** | `0x80000000` | 256 KiB | HPM 启动头 + 最小 Zephyr + EtherCAT + Flash 烧录与跳转逻辑（在线升级永不擦写） |
| **正常区（App Slot）** | `0x80040000` | 320 KiB | 业务 APP 固定链接地址（XIP 执行） |
| **接收区（Rx Slot）** | `0x80090000` | 320 KiB | 接收上位机下发的固件包并做校验 |
| **状态区 A / B（2 页）** | `0x800E0000` | 8 KiB | 两个 4 KiB 扇区轮转（Ping-Pong），保存烧录状态与元数据，防写状态时掉电损坏 |
| **保留区** | `0x800E2000` | 120 KiB | 预留（后续扩展或参数存储） |

> 注：APP 需独立配置链接起始地址为 `0x80040000`（并通过 `zephyr,code-partition` 绑定到正常区），并在固件头中附带长度与校验信息（构建脚本打包生成 `.bin` 升级包）。

---

## 3. 持久化状态机与掉电/重启恢复

### 3.1 持久状态定义（存入状态区 A/B）

状态结构体采用 `magic + seq + state + fw_size + fw_crc32 + rx_bytes + app_valid + crc32` 格式，每次更新写入另一页并递增 `seq`，重启时取 `crc32` 合法且 `seq` 最大的一页：

| 持久状态 | 含义 | 重启进入 Bootloader 后的判定与处理 |
|---|---|---|
| `IDLE` | 空闲，正常区有效，无未完成烧录 | 正常等待上位机决定；若上位机选择不烧录且正常区校验通过，直接跳转 |
| `RECEIVING` | 正在擦除或写入**接收区** | 判定为 **`RX_INTERRUPTED`（上次接收被打断）**。此时正常区未动且完好，上报打断状态，上位机可决定“重新传”或“放弃更新直接跳正常区” |
| `RX_VERIFIED` | **接收区**已收齐且校验通过，尚未写正常区 | 正常区仍为旧版完好。重启后上报“已有校验通过的候选固件”，上位机可直接指令写入正常区（无需重传），或指令放弃并跳正常区 |
| `FLASHING_APP` | 正在备份/交换并写入**正常区** | 判定为 **`FLASH_INTERRUPTED`（上次写正常区被打断）**。先按备份/交换区现场恢复，严禁直接盲跳 |
| `TRIAL` | 新版已写入正常区，**带看门狗跳转试运行中**（尚未被 APP 确认） | 若未确认就再次进入 Bootloader（说明新版卡死/看门狗复位/掉电），立即判定试运行失败，**自动回退旧版** |
| `REVERTING` | 正在把保留的旧版固件写回正常区 | 若回退途中再次断电，重启后继续完成回退，直到正常区恢复为旧版 |
| `ROLLED_BACK` | 已自动回退至旧版固件 | 上报“新版试运行失败、已回退旧版”，留在 Bootloader 等待上位机放行启动旧版或重新上传 |
| `CONFIRMED` / `COMPLETED` | 新版 APP 已成功启动、喂狗并自检确认 | 旧版不再需要保留（下一次接收新固件时可覆写），后续启动直接按 `IDLE` 处理 |

### 3.2 不立刻擦除旧代码 + 看门狗防卡死回退设计

为了防止“新版固件写进正常区后启动卡死/跑飞导致彻底变砖”，写入正常区时**不能直接把旧版擦掉丢弃**，必须保留旧版并配合硬件看门狗做试运行确认：

1. **旧版固件如何保留（两种实现方式供审查选择）**：
   - **方式 A（推荐，不依赖外挂芯片）：主 Flash `scratch` 双槽交换（Swap）**
     - 利用已规划的 64 KiB `scratch_partition`（`0x800E2000`），将 `slot0`（旧版 V1）与 `slot1`（已校验新版 V2）逐扇区对调。
     - 交换完成后：`slot0` 中是 **V2（试运行）**，`slot1` 中完整保留着 **V1（旧版保底）**。
   - **方式 B（实现最简单）：利用板载 W25Q128（16 MiB）备份旧版**
     - 擦写 `slot0` 前，先把 `slot0` 中的旧版 V1 拷贝到 SPI2 的 `w25q128` 备份区并校验；再把 `slot1` 的 V2 写入 `slot0`。
     - 若需回退，直接从 `w25q128` 把 V1 写回 `slot0` 即可，无需复杂的 Swap 断点状态机。
2. **看门狗试运行与自动回退流程**：
   - **跳转前**：Bootloader 将状态持久化为 `TRIAL`（同时保留旧版校验信息），**开启硬件看门狗（例如超时 3~5 秒）**，再跳转到 `slot0` 试运行新版 APP。
   - **APP 正常启动**：新版 APP 启动后立即周期性喂狗；待基础外设与 EtherCAT 初始化完成（自检通过）后，由 APP 调用状态接口将持久状态改写为 `CONFIRMED`（确认新版可用）。
   - **APP 卡死 / 跑飞**：若新版 APP 死循环、HardFault 或未能正常初始化，未在超时时间内喂狗，**硬件看门狗强制复位 MCU** 重新进入 Bootloader。
   - **自动回退**：Bootloader 启动后读到持久状态仍为 `TRIAL`（说明上次没来得及确认就复位了），立刻将状态置为 `REVERTING`，把保留的旧版 V1 恢复写回 `slot0` 并校验，完成后记为 `ROLLED_BACK`，停在 Bootloader 向上位机报告“新版卡死已回退”，由上位机决定放行启动旧版。

---

## 4. EtherCAT 通信与上位机状态区分

### 4.1 怎么让上位机一眼分清 Bootloader 和 APP？

Bootloader 和 APP 都会初始化 EtherCAT，建议从**协议层和对象字典/PDO**两处做明确隔离：

1. **运行模式标识（核心）**：
   - 在 EtherCAT CoE 对象字典（或 Bootloader / APP 共用的状态查询对象，如 `0x2000` 状态字）中定义 `node_mode`：
     - `0x01` = **Bootloader 模式**
     - `0x02` = **APP 正常运行模式**
   - 若同时使用 TxPDO，可在 TxPDO 帧头或专用状态位中区分：例如 APP 使用原 `"PDB1"` 帧头，Bootloader 使用 `"BOOT"` 帧头（或在 `FeedbackHeader` / 状态对象中显式带出当前模式），避免上位机把 Bootloader 的空数据当成正常云台/底盘反馈。
2. **Bootloader 上报的状态信息（供上位机决策）**：
   - `node_mode`：`BOOTLOADER`
   - `boot_state`：`IDLE` / `RX_INTERRUPTED` / `RX_VERIFIED` / `FLASH_INTERRUPTED` / `COMPLETED`
   - `app_valid`：正常区当前校验是否通过（`true` / `false`，若为 `false` 则上位机禁止下发跳转）
   - `rx_bytes` / `target_size` / `target_crc32`：上次接收进度与目标包信息
   - `last_error`：上次失败原因（如校验失败、Flash 擦写错误、接收超时等）

### 4.2 上位机与 Bootloader 交互流程

```mermaid
flowchart TD
    Reset["上电 / 软复位"] --> BootInit["进入 Bootloader: 读状态页 + 校验正常区/接收区"]
    BootInit --> EcatInit["初始化最小 EtherCAT 从站 (node_mode = BOOTLOADER)"]
    EcatInit --> WaitCmd["等待上位机读取状态并下发决定"]

    WaitCmd -->|"指令: 跳转 APP (且 app_valid == true)"| Cleanup["关闭定时器/中断/ECAT 外设"]
    Cleanup --> Jump["跳转到正常区 0x80040000 执行 APP"]
    Jump --> AppRun["APP 初始化 ECAT (node_mode = APP)"]
    AppRun -->|"上位机下发: 进 Bootloader"| SoftReset["MCU 软复位"] --> Reset

    WaitCmd -->|"指令: 开始更新 (size, crc32)"| EraseRx["状态写 RECEIVING -> 擦除接收区"]
    EraseRx --> RecvData["通过 EtherCAT 接收固件分片写入接收区"]
    RecvData -->|"中途断电/重启"| BootInit
    RecvData -->|"收齐后整包回读校验"| Verify{"校验通过?"}
    Verify -->|"失败"| FailState["状态记错 / 保留正常区 -> 返回 WaitCmd"]
    Verify -->|"通过"| Verified["状态写 RX_VERIFIED -> 等待上位机确认写入 (或直接执行)"]
    Verified -->|"指令: 写入正常区"| FlashApp["状态写 FLASHING_APP -> 备份/交换旧版并写入新版到正常区"]
    FlashApp -->|"中途断电/重启"| BootInit
    FlashApp --> VerifyApp{"正常区回读校验?"}
    VerifyApp -->|"通过"| Trial["状态写 TRIAL + 开启硬件看门狗 -> 跳转试运行新版"]
    Trial -->|"APP 自检通过并喂狗"| Confirm["APP 写状态 CONFIRMED (升级完成)"]
    Trial -->|"APP 卡死/看门狗超时复位"| Revert["Bootloader 检测到 TRIAL -> 自动回退旧版 (ROLLED_BACK)"]
    Revert --> WaitCmd
```

### 4.3 固件下发通道选型建议

| 方式 | 优点 | 缺点 | 建议 |
|---|---|---|---|
| **FoE（File over EtherCAT）** | EtherCAT 标准固件传输协议，适合大文件分包、重传、流式写入 | 需确认当前 EtherCAT 协议栈（`midlayer/ethercat`）是否已实现 FoE 状态机 | 若协议栈已支持或容易补齐，**优先选 FoE** |
| **CoE SDO 分块下载（0x2001 控制 + 0x2002 数据块）** | 完全复用现有 CoE 邮箱与 SDO 读写框架，无需新增协议层，状态机自己 100% 可控 | 单包受 SDO 缓冲大小限制（如每次 256 B / 512 B），传输稍慢但 200 KiB 固件几秒内即可传完 | 若当前只开了 CoE SDO，**工程落地最快、最稳** |

> 建议先核查 `zephyr_user/midlayer/ethercat` 中 FoE 的支持情况：若未实现 FoE，首版直接用 **CoE SDO 分块写 + 偏移校验** 落地，协议简单且掉电断点信息天然好记录。

### 4.4 Bootloader 与 APP 使用不同 PDO 的处理方案

Bootloader（状态上报/烧录控制）与 APP（256 B 电机/IMU/遥控周期控制）的 PDO 布局不同。如果主站沿用同一套缓存的 PDO 映射或强行下发 APP 的 SM2/SM3 长度给 Bootloader，会导致 SM 配置报错或数据误解析。按以下三点解决：

1. **用 `0x1018`（Identity Object）和 SII 区分身份**：
   - Bootloader 与 APP 使用**不同的 `RevisionNo`**（或不同的 `ProductCode`，例如 Bootloader 固定 `RevisionNo = 0x00010000`，APP 为 `0x00020000`）。
   - 主站重新扫描从站时，根据 `0x1018` 即可区分当前连接的是 Bootloader 还是 APP，**禁止把 APP 的 PDO 缓存/ESI 配置套用到 Bootloader 上**。
2. **PDO 切换策略（推荐二选一）**：
   - **策略 A（推荐：Bootloader 仅在 PREOP 通信）**：Bootloader 只在 **PREOP** 阶段通过 CoE SDO（或 FoE）与上位机交互，不请求也不需要进入 SAFEOP/OP。PREOP 下不启用周期性 SM2/SM3 PDO，天然不存在 PDO 冲突。若需跳转 APP，主站在 PREOP 下发跳转指令即可。
   - **策略 B（Bootloader 独立精简 PDO + 主站按模式重映射）**：若 Bootloader 也需进 OP 走 PDO（如高频看状态/传输），Bootloader 在自己的 SII 与 CoE `0x1600 / 0x1A00 / 0x1C12 / 0x1C13` 中声明自己精简的 PDO 大小与映射；主站在检测到 `0x1018` 为 Bootloader 后，**重新从从站读取 CoE PDO 映射**（或加载 Bootloader 对应的 ESI/PDO 定义），切勿写死 APP 的 256 B 长度。
   - *补充兜底（**公共帧头对齐，最推荐在当前 256 B PDO 架构下使用**）*：
     Bootloader 与 APP 保持相同的 256 B SM2/SM3 长度，**并让两者 TxPDO/RxPDO 的前几个字段在相同偏移处完全对齐**：
     - **TxPDO 公共头（前 10 B 完全一致）**：
       - `+0` `uint32_t magic`：魔数头（如统一用 `"PDB1"` 或分别用 `"BOOT"` / `"PDB1"`）
       - `+4` `uint32_t feedback_seq`：递增帧号
       - `+8` `uint8_t node_mode`：`1 = Bootloader`，`2 = App`
       - `+9` `uint8_t boot_state`：当前持久状态（如 `Idle` / `Receiving` / `Trial` / `RolledBack` / `Confirmed`）
       - 上位机先读公共头里的 `magic` + `node_mode` + `boot_state`，即可立刻判定下位机处于 Bootloader 还是 APP、是否在试运行或刚回退，然后再按 `node_mode` 分支解析后面各自的载荷（Bootloader 状态/进度 vs APP 云台/底盘/IMU/遥控）。
     - **RxPDO 公共头（前 9 B 对齐）**：`magic`（+0）+ `cmd_seq`（+4）+ `node_cmd`（+8），例如 APP 收到 `node_cmd = EnterBootloader` 时即可软复位进 Bootloader，Bootloader 收到 `JumpApp` / `StartUpdate` 等命令则执行对应动作。
3. **模式切换时强制触发主站重新枚举**：
   - Bootloader 跳转到 APP 前（以及 APP 软复位回 Bootloader 时），先关闭 ESC/PHY（制造一次明确的链路断开），待新程序重新初始化 ESC 后，主站会感知到掉线重连并重新走 INIT → PREOP 扫描与 PDO 映射流程，彻底避免“带旧 PDO 映射跨模式运行”。

---

## 5. 工程目录组织与 Shell 调试支持

### 5.1 目录结构（独立 `bootloader/` 应用，与 `project/` 平级）

Bootloader 与 APP 是两份独立链接、独立编译的 Zephyr 固件，在仓库根目录新建 `bootloader/`：

```text
sentinel/
├── bootloader/                 # 独立 Zephyr 应用（链接地址 0x80000000，256 KiB）
│   ├── CMakeLists.txt          # 复用 zephyr_user 的 framework/midlayer/zephyr
│   ├── Kconfig                 # 开启最小驱动、ECAT、Flash 及 USE_CMD_SHELL
│   ├── prj.conf                # 最小配置（不开电机/IMU/遥控）
│   ├── boards/hpm/hpm5e31gn1/  # Bootloader 专用 overlay（Flash 分区、shell-uart）与 conf
│   └── thread/ (或 src/)       # ECAT 接收、校验、状态机、跳转与 Shell 命令
├── project/                    # 现有业务 APP（链接地址 0x80040000，320 KiB）
└── topic/
    └── boot_state/             # Bootloader 与 APP 共用的状态结构体、magic 与状态枚举
```

### 5.2 接入现有 Shell（`USE_CMD_SHELL`）

- **调试与可观测性**：Bootloader 启用 `USE_CMD_SHELL`（`DUST_CMD_SHELL_LOG` / `DUST_CMD_SHELL_VAR`），256 KiB 空间完全满足需求。可在串口直接查看启动日志、状态页解析结果，并预留调试命令（如查询状态、手动跳转、手动擦除接收区）。
- **跳转前收尾要求**：在跳转到正常区 APP 前，必须连同 ECAT 一起**停止 Shell 线程并关闭 `uart0` 中断/DMA**，防止跳转后旧串口中断打入 Bootloader 地址空间；进入 APP 后由 APP 重新接管初始化 `uart0`。

---

## 6. 分阶段实施计划

1. **阶段一：Flash 分区与持久化状态模块**
   - 在 `hpm5e31gn1.overlay` 中按 256K / 320K / 320K / 8K 重划分区。
   - 实现双页 Ping-Pong 状态读写与 CRC32 校验模块（独立单元测试/上板验证掉电写入一致性）。
2. **阶段二：最小 Bootloader 骨架与 RISC-V 跳转验证**
   - 建立独立的 Bootloader 构建目标（与业务 APP 分离），实现跳转到 `0x80040000`（关闭外设、重设向量表/栈指针、跳转）。
   - 验证“Bootloader 无条件跳转到带偏移链接的 APP”跑通，且 APP 能正常初始化全部外设和 EtherCAT。
3. **阶段三：Bootloader 接入最小 EtherCAT（控制 + 接收 + 校验）**
   - 在 Bootloader 中初始化最小 EtherCAT 从站（上报 `node_mode = BOOTLOADER` 与 `boot_state`）。
   - 实现固件接收（SDO 分块或 FoE）、整包校验、接收区搬运至正常区及回读校验。
   - 在 APP 的 EtherCAT 侧补充 `node_mode = APP` 标识及“软件复位进入 Bootloader”命令。
4. **阶段四：异常与掉电打断测试**
   - 模拟接收区写到一半复位 -> 验证 `RX_INTERRUPTED` 上报及正常区仍可跳转。
   - 模拟接收校验通过后复位 -> 验证 `RX_VERIFIED` 可直接恢复写入正常区。
   - 模拟写正常区到一半复位 -> 验证 `FLASH_INTERRUPTED` 拦截盲跳，并可从接收区恢复写入成功。
