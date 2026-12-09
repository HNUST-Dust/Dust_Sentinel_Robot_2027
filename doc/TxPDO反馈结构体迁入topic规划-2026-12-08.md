# TxPDO 反馈结构体迁入用户层 topic 规划

> 文档版本：1.0
> 日期：2026-12-08
> 范围：`project/thread/ecat/` 的 TxPDO 反馈结构体迁入 `sentinel/topic/`
> 前置事实：本版已按用户要求删除 `FeedbackHeader` 中 5 个未用字段（`applied_command_seq` / `operation_ack_seq` / `fault_code` / `armed_mask` / `can_health`），头长 34 B → **24 B**；`pdo_layout.hpp` 的布局常量与断言尚未跟随，当前处于断言失败状态，由本文档步 1 修复。

---

## 1. 背景

`project/thread/ecat/pdo_layout.hpp` 目前同时承担三件事：

1. 定义协议常量与 TxPDO/RxPDO 各块偏移；
2. 定义全部线格式结构体（头、遥控、IMU、电机、命令、诊断）；
3. 用 `PdoInputs` / `PdoOutputs` 把各块组装成 256 B 帧，并用 `static_assert` 固定偏移。

用户要求：TxPDO 的单个反馈结构体（`RemoteFeedback` / `ImuFeedback` / `MotorFeedback`）放到用户层 topic（`sentinel/topic/`），偏移量也在 topic 内完成；`pdo_layout.hpp` 只保留"组装"职责。`FeedbackHeader` 不迁，留在 `pdo_layout.hpp`。

`trd_ecat.cpp` 里的 `topic::remote_to::Message` / `topic::imu_to::Message` 是 zbus 线程间输入源，与本次迁移无关、不改。

## 2. 目标与非目标

### 2.1 目标

| 内容 | 迁移后位置 |
|---|---|
| `RemoteFeedback` / `ImuFeedback` / `MotorFeedback` 结构体定义 | `topic/ecat_tx_pdo/ecat_tx_pdo.hpp` |
| `kRemoteOffset` / `kImuOffset` / `kMotorFeedbackOffset` | 同上，由结构体尺寸推导 |
| 三个结构体的 `sizeof` / `is_trivially_copyable` 断言 | 同上 |
| `FeedbackHeader` | 留在 `pdo_layout.hpp` |
| `PdoInputs` / `PdoOutputs` 组装、`#pragma pack`、帧长与偏移断言 | 留在 `pdo_layout.hpp` |

### 2.2 非目标（本轮不改）

- **RxPDO 一侧**：`CommandHeader` / `ChassisCommand` / `DiagnosticRequest` / `kMotorCommandOffset` / `kDeviceOperationOffset` / `kDiagnosticOffset` 全部留在 `pdo_layout.hpp`。
- **`FeedbackHeader` 不迁入 topic**（用户明确）。
- **`trd_ecat.cpp` / `trd_ecat.hpp` 不改**：只通过 `PdoInputs` 访问字段，不直接引用三个结构体类型名。
- 不改 zbus 消息（`remote_to` / `imu_to`）、不改线程逻辑、不改 PDO 收发流程。

## 3. 目标结构与装配

```text
sentinel/
├── topic/
│   ├── Kconfig                     # 追加 DUST_TPC_ECAT_TX_PDO
│   ├── CMakeLists.txt              # 追加 if(CONFIG_DUST_TPC_ECAT_TX_PDO) include 块
│   └── ecat_tx_pdo/
│       └── ecat_tx_pdo.hpp         # 新建：三个反馈结构体 + 偏移 + 断言
└── project/
    ├── Kconfig                     # TRD_ECAT 追加 select DUST_TPC_ECAT_TX_PDO
    └── thread/ecat/
        ├── pdo_layout.hpp          # 只留 FeedbackHeader + 组装
        └── README.md               # TxPDO 行同步新尺寸
```

装配链（现有机制，不需要新增）：

1. `project/CMakeLists.txt` 已把 `<用户区>/topic` 加入 `ZEPHYR_EXTRA_MODULES` 并 `add_subdirectory`；
2. `topic/zephyr/module.yml` 的 `build.kconfig: Kconfig` 自动加载 topic Kconfig；
3. `topic/CMakeLists.txt` 的条件块决定是否把 `ecat_tx_pdo/` 加进 include 路径；
4. `project/Kconfig` 的 `TRD_ECAT` 用 `select` 打开门禁。

## 4. 布局定值

### 4.1 TxPDO 头 `FeedbackHeader`（24 B，留在 pdo_layout.hpp）

| 字段 | 类型 | 偏移（B） | 大小（B） |
|---|---|---|---|
| `magic` | `uint32_t` | 0 | 4 |
| `proto_major` | `uint16_t` | 4 | 2 |
| `proto_minor` | `uint16_t` | 6 | 2 |
| `mcu_boot_id` | `uint32_t` | 8 | 4 |
| `feedback_seq` | `uint32_t` | 12 | 4 |
| `mcu_tick_us` | `uint32_t` | 16 | 4 |
| `accepted_host_session` | `uint16_t` | 20 | 2 |
| `status_flags` | `uint16_t` | 22 | 2 |
| **合计** | | | **24** |

### 4.2 TxPDO 全帧（256 B）

| 块 | 偏移（B） | 大小（B） |
|---|---|---|
| `FeedbackHeader` | 0 | 24 |
| `RemoteFeedback` | 24 | 28 |
| `ImuFeedback` | 52 | 50 |
| `MotorFeedback[4]` | 102 | 48 |
| `padding` | 150 | 106 |
| **合计** | | **256** |

对应常量：`kRemoteOffset = 24`、`kImuOffset = 52`、`kMotorFeedbackOffset = 102`。

## 5. 执行步表

> **P0 拆成 1 步，P1 拆成 6 步，每次只执行一步。**
> 用户说"开始第 N 步" = 只改表格里那一个文件，改完停下报告，等"继续"。
> 不许一次做多步，不许跨步连带改（必要时见每步的「连带」栏）。
> **编译状态：步 1 完成后恢复可编译；步 2~7 每一步做完都是可编译状态，不存在编不过的中间态。**

### P0 恢复布局一致

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 1 | `project/thread/ecat/pdo_layout.hpp` | 偏移常量 34/62/112 → 24/52/102；`padding[96]` → `padding[106]`；`sizeof(FeedbackHeader) == 34` → `== 24` | 无 | 无；本步做完断言全过 |

### P1 迁入 topic

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 2 | `topic/ecat_tx_pdo/ecat_tx_pdo.hpp`（新建） | 三个结构体 + 三个偏移常量 + 尺寸/可平凡复制断言，内容见 §6.2 | 步 1 | 新文件未被引用，不影响编译 |
| 3 | `topic/Kconfig` | 追加 `config DUST_TPC_ECAT_TX_PDO`（`default n`） | 步 2 | 门禁未 select，无影响 |
| 4 | `topic/CMakeLists.txt` | 追加 `if(CONFIG_DUST_TPC_ECAT_TX_PDO)` 的 include 块（header-only，无 `target_sources`） | 步 3 | 门禁未开，无影响 |
| 5 | `project/Kconfig` | `TRD_ECAT` 追加 `select DUST_TPC_ECAT_TX_PDO` | 步 4 | 门禁打开，`ecat_tx_pdo/` 进入 include 路径；此时无人 include，编译不变 |
| 6 | `project/thread/ecat/pdo_layout.hpp` | 删除三个结构体与三个偏移常量；`#include "ecat_tx_pdo.hpp"`；`PdoInputs` 成员与断言改用 `topic::ecat_tx_pdo::` 限定名 | 步 5 | 三个类型的唯一定义切到 topic；本步做完可编译 |
| 7 | `project/thread/ecat/README.md` | TxPDO 行更新为 `FeedbackHeader 24 B + RemoteFeedback 28 B + ImuFeedback 50 B + MotorFeedback[4] 48 B + padding 106 B` | 步 6 | 纯文档，不影响编译 |

## 6. 各步 old → new

### 6.1 步 1：`pdo_layout.hpp` 修复布局常量

**old：**

```cpp
static constexpr uint16_t kRemoteOffset          = 34;
static constexpr uint16_t kImuOffset             = 62;
static constexpr uint16_t kMotorFeedbackOffset   = 112;
```

```cpp
    uint8_t        padding[96];            // 补齐到 256 B
```

```cpp
static_assert(sizeof(FeedbackHeader) == 34);
```

**new：**

```cpp
static constexpr uint16_t kRemoteOffset          = 24;
static constexpr uint16_t kImuOffset             = 52;
static constexpr uint16_t kMotorFeedbackOffset   = 102;
```

```cpp
    uint8_t        padding[106];           // 补齐到 256 B
```

```cpp
static_assert(sizeof(FeedbackHeader) == 24);
```

### 6.2 步 2：新建 `topic/ecat_tx_pdo/ecat_tx_pdo.hpp`

完整内容：

```cpp
/**
 * @file ecat_tx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT TxPDO 反馈线格式：遥控 / IMU / 单电机
 * @version 0.1
 * @date 2026-12-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace topic::ecat_tx_pdo {

#pragma pack(push, 1)

/**
 * @brief TxPDO 遥控反馈
 */
struct RemoteFeedback
{
    uint32_t source_seq;               // 遥控消息帧序号，每解析一帧自增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs（非 PDO 组帧时刻）
    float    axis[4];                  // 归一化 [-1, 1]：chassisx / chassisy / yaw / pitch
    uint16_t controls;                 // 开关位：bit0 整车总开关、bit1 底盘 Spin、bit2 射击、bit3 装填、bit4 自瞄、bit5 超级电容、bit6~10 自定义
    uint8_t  protocol;                 // 遥控协议；0 = 未报告（本版恒 0）
    uint8_t  status;                   // bit0 = 收到过有效遥控帧；bit1 保留
};

/**
 * @brief TxPDO IMU 反馈
 */
struct ImuFeedback
{
    uint32_t source_seq;               // IMU 姿态帧序号，每解算一帧自增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs
    float    quaternion[4];            // 姿态四元数 w, x, y, z
    float    gyro[3];                  // 角速度，rad/s
    float    accel[3];                 // 加速度，m/s²
    uint16_t flags;                    // bit0 = 已产生过姿态；其余保留为 0
};

/**
 * @brief TxPDO 单电机反馈（每槽 12 B）
 */
struct MotorFeedback
{
    uint16_t id;                       // 槽位号 0..3
    uint16_t status;                   // bit0 在线；bit1 故障
    float    omega;                    // 轮角速度 rad/s
    float    current;                  // 实际电流 A
};

#pragma pack(pop)

// TxPDO 内偏移；FeedbackHeader（24 B，定义在 pdo_layout.hpp）位于帧首
static constexpr uint16_t kRemoteOffset        = 24;
static constexpr uint16_t kImuOffset           = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset = kImuOffset + sizeof(ImuFeedback);

static_assert(sizeof(float) == 4);
static_assert(sizeof(RemoteFeedback) == 28);
static_assert(sizeof(ImuFeedback) == 50);
static_assert(sizeof(MotorFeedback) == 12);
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<MotorFeedback>);

} // namespace topic::ecat_tx_pdo
```

说明：

- `kRemoteOffset` 的 `24` 就是 `FeedbackHeader` 的长度；头一旦再变，`pdo_layout.hpp` 里 `offsetof(PdoInputs, remote) == kRemoteOffset` 的断言会先失败，不会静默错位。
- 后两个偏移用前一结构体尺寸推导，不再出现裸数字 52 / 102。

### 6.3 步 3：`topic/Kconfig` 追加门禁

**追加到文件末尾：**

```kconfig
config DUST_TPC_ECAT_TX_PDO
    bool "EtherCAT TxPDO feedback layout"
    default n
    help
      EtherCAT TxPDO wire-format structs and offsets.
```

### 6.4 步 4：`topic/CMakeLists.txt` 追加装配块

**追加到文件末尾：**

```cmake
if(CONFIG_DUST_TPC_ECAT_TX_PDO)
    target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ecat_tx_pdo)
endif()
```

说明：本目录是纯头文件，不产生编译单元，所以只有 include 路径，没有 `target_sources`。

### 6.5 步 5：`project/Kconfig` 打开门禁

**old：**

```kconfig
config TRD_ECAT
    bool "HPM5E31 EtherCAT slave"
    default y
    select DUST_ECAT_HAL_HPM
    select DUST_COM_ETHERCAT
    select DUST_DEV_ECAT_PHY_RTL8201F
    select DUST_ECAT_SII_FLASH_READONLY
    select DUST_MOD_DEV_CHASSIS
```

**new（只加一行）：**

```kconfig
config TRD_ECAT
    bool "HPM5E31 EtherCAT slave"
    default y
    select DUST_ECAT_HAL_HPM
    select DUST_COM_ETHERCAT
    select DUST_DEV_ECAT_PHY_RTL8201F
    select DUST_ECAT_SII_FLASH_READONLY
    select DUST_MOD_DEV_CHASSIS
    select DUST_TPC_ECAT_TX_PDO
```

### 6.6 步 6：`pdo_layout.hpp` 改为只做组装

**6.6.1 include 追加**

old：

```cpp
#include <cstddef>
#include <cstdint>
#include <type_traits>
```

new：

```cpp
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "ecat_tx_pdo.hpp"
```

**6.6.2 删除三个偏移常量**

old：

```cpp
static constexpr uint16_t kRemoteOffset          = 24;
static constexpr uint16_t kImuOffset             = 52;
static constexpr uint16_t kMotorFeedbackOffset   = 102;
```

new：整段删除（`kMotorCommandOffset` / `kDeviceOperationOffset` / `kDiagnosticOffset` 保留不动）。

**6.6.3 删除三个结构体**

删除 `RemoteFeedback`、`ImuFeedback`、`MotorFeedback` 三个结构体连同各自的 Doxygen 注释，整段移出（内容已在 6.2 落地）。

**6.6.4 `PdoInputs` 改用限定名**

old：

```cpp
struct PdoInputs
{
    FeedbackHeader header;
    RemoteFeedback remote;
    ImuFeedback    imu;
    MotorFeedback  motor_feedback[4];      // 槽 0–3 对应 CAN ID 0x201–0x204
    uint8_t        padding[106];           // 补齐到 256 B
};
```

new：

```cpp
struct PdoInputs
{
    FeedbackHeader header;
    topic::ecat_tx_pdo::RemoteFeedback remote;
    topic::ecat_tx_pdo::ImuFeedback    imu;
    topic::ecat_tx_pdo::MotorFeedback  motor_feedback[4];      // 槽 0–3 对应 CAN ID 0x201–0x204
    uint8_t                            padding[106];           // 补齐到 256 B
};
```

**6.6.5 断言调整**

old：

```cpp
static_assert(std::is_trivially_copyable_v<FeedbackHeader>);
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<CommandHeader>);
static_assert(std::is_trivially_copyable_v<DiagnosticRequest>);
```

new（三个已迁走的删除，其余保留）：

```cpp
static_assert(std::is_trivially_copyable_v<FeedbackHeader>);
static_assert(std::is_trivially_copyable_v<CommandHeader>);
static_assert(std::is_trivially_copyable_v<DiagnosticRequest>);
```

old：

```cpp
static_assert(sizeof(RemoteFeedback) == 28);
static_assert(sizeof(ImuFeedback) == 50);
static_assert(sizeof(MotorFeedback) == 12);
```

new：整段删除（尺寸断言已随结构体进 topic）。

old：

```cpp
static_assert(offsetof(PdoInputs, remote) == kRemoteOffset);
static_assert(offsetof(PdoInputs, imu) == kImuOffset);
static_assert(offsetof(PdoInputs, motor_feedback) == kMotorFeedbackOffset);
```

new：

```cpp
static_assert(offsetof(PdoInputs, remote) == topic::ecat_tx_pdo::kRemoteOffset);
static_assert(offsetof(PdoInputs, imu) == topic::ecat_tx_pdo::kImuOffset);
static_assert(offsetof(PdoInputs, motor_feedback) == topic::ecat_tx_pdo::kMotorFeedbackOffset);
```

### 6.7 步 7：`README.md` 同步 TxPDO 行

old：

```markdown
| TxPDO，下位机 → 主站 | `PdoInputs`：`FeedbackHeader` 40 B + `RemoteFeedback` 32 B + `ImuFeedback` 56 B + 电机反馈区 128 B（预留） |
```

new：

```markdown
| TxPDO，下位机 → 主站 | `PdoInputs`：`FeedbackHeader` 24 B + `RemoteFeedback` 28 B + `ImuFeedback` 50 B + `MotorFeedback[4]` 48 B + 保留 106 B |
```

## 7. 验证清单

每一步做完按本步勾选；编译由用户执行。

- [ ] 步 1：`pdo_layout.hpp` 无 `34` / `62` / `112` 残留偏移；编辑器断言错误消失；`sizeof(FeedbackHeader)` 为 24。
- [ ] 步 2：`topic/ecat_tx_pdo/ecat_tx_pdo.hpp` 存在；`grep -n "struct RemoteFeedback" project/thread/ecat/pdo_layout.hpp` 此时仍有（步 6 才删），两处不冲突。
- [ ] 步 3：`grep -n "DUST_TPC_ECAT_TX_PDO" topic/Kconfig` 有 1 条。
- [ ] 步 4：`grep -n "DUST_TPC_ECAT_TX_PDO" topic/CMakeLists.txt` 有 1 条。
- [ ] 步 5：`grep -n "select DUST_TPC_ECAT_TX_PDO" project/Kconfig` 有 1 条。
- [ ] 步 6：
  - `grep -rn "struct RemoteFeedback\|struct ImuFeedback\|struct MotorFeedback" project/thread/ecat/` 为空；
  - `grep -n "kRemoteOffset\|kImuOffset\|kMotorFeedbackOffset" project/thread/ecat/pdo_layout.hpp` 只剩三行断言引用；
  - 用户编译通过，`PdoInputs` / `PdoOutputs` 的 256 B 断言通过。
- [ ] 步 7：README TxPDO 行与 §4.2 一致。

## 8. 风险与注意

1. **协议偏移变化**：删字段后 TxPDO 的 `RemoteFeedback` 从 34 移到 24、`ImuFeedback` 从 62 移到 52、`MotorFeedback` 从 112 移到 102。主站解析必须按新偏移；这是用户已确认的协议变更。
2. **`#pragma pack` 只包结构体**：topic 头里 `pack(push,1)`/`pop` 紧贴三个结构体，偏移常量与断言在 pack 之外，不影响其它头文件。
3. **不新增 `.cpp`、不加 zbus 通道**：`ecat_tx_pdo` 只是线格式定义，不是线程间通道，Kconfig 不 `select ZBUS`。
4. **`FeedbackHeader` 与偏移常量的跨文件耦合**：靠 `pdo_layout.hpp` 的 `offsetof` 断言兜底；头长度再变时先改 `kRemoteOffset` 再编译。
5. **不改 `trd_ecat.cpp` / `trd_ecat.hpp`**：字段名与顺序不变，`FillInputs` 与 `GetInputs` 行为不变。
