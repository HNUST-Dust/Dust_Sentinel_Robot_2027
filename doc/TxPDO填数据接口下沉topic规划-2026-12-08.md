# TxPDO 填数据接口下沉 topic 规划

> 文档版本：1.0
> 日期：2026-12-08
> 范围：`project/thread/ecat/trd_ecat.cpp` 的 `PackControls` / `FillInputs` 拆分，填数据逻辑交给 topic 层
> 前置：TxPDO 三个反馈结构体已迁到 `topic/ecat_tx_pdo/`（见 `TxPDO反馈结构体迁入topic规划-2026-12-08.md`）

---

## 1. 背景

`trd_ecat.cpp` 现在自己知道每个 TxPDO 字段的来历和语义：

- `PackControls()` 把 `topic::remote_to::Message` 的 11 个开关/模式位按位打包成 `controls`；
- `FillInputs()` 逐字段把遥控、IMU 消息搬进线格式，还把 `chassis_.Read()` 的四个值按槽位抄进 `motor_feedback[]`。

这些映射知识属于"线格式 ↔ 业务消息"的翻译，和 EtherCAT 线程的收发调度无关。线程里留这段代码 = 每加一个字段就要在 trd 改一次，且 `trd_ecat.cpp` 同时依赖 `remote_to` / `imu_to` / `chassis` 三种数据源。

## 2. 目标

**topic 侧的结构体自己提供"填数据"接口**，`trd_ecat.cpp` 只调用、不再逐字段赋值。

| 数据块 | 来源 | 填数据接口（新增） |
|---|---|---|
| `RemoteFeedback` | `topic::remote_to::Message` | `RemoteFeedback::Fill(const ::topic::remote_to::Message&)` |
| `ImuFeedback` | `topic::imu_to::Message` | `ImuFeedback::Fill(const ::topic::imu_to::Message&)` |
| `DjiMotorFeedback` | `chassis::Feedback` 的四个值 | `DjiMotorFeedback::Fill(uint16_t slot, uint16_t status, float omega, float current)` |
| `FeedbackHeader` | EtherCAT 线程自身状态（boot_id / seq / 时刻 / 会话） | **不迁**，仍由 `trd_ecat.cpp` 填 |

**为什么头不迁**：`FeedbackHeader` 在 `pdo_layout.hpp`，字段全部来自 trd 的线程状态（`boot_id_`、`feedback_seq_`、`NowUs()`、`accepted_session_`），topic 层看不到这些，给它做 Fill 只能传 6 个裸参数，没有收益。

**为什么电机反馈收原始值**：`DjiMotorFeedback` 若直接收 `chassis::Feedback`，topic 就要 include 用户层 modules 的头，topic → modules 是倒挂。收四个原始值，由 `trd_ecat.cpp` 从 `chassis_.Read()` 取出后传进来。

## 3. 目标依赖方向

```text
topic/ecat_tx_pdo/  ──include──►  framework/topic/remote_to（remote_to.hpp）
                    ──include──►  framework/topic/imu_to  （imu_to.hpp）
                    ──不依赖──►   modules/chassis（只收原始值）
project/thread/ecat/trd_ecat.cpp ──调用──► topic::ecat_tx_pdo 的 Fill
```

`remote_to.hpp` / `imu_to.hpp` 的 include 路径由 `DUST_TPC_REMOTE_TO` / `DUST_TPC_IMU_TO` 提供（`framework/modules/Kconfig` 的 IMU / REMOTE 门禁 select，当前工程两个都为 `y`），`trd_ecat.cpp` 现在就是这么 include 的。

## 4. 目标代码

### 4.1 `topic/ecat_tx_pdo/ecat_tx_pdo.hpp`（加 2 个 include + 3 个声明）

```cpp
#include "remote_to.hpp"
#include "imu_to.hpp"
```

三个结构体各加一个声明（`.hpp` 方法原型只写签名 + 行尾注释，不加 Doxygen）：

```cpp
struct RemoteFeedback
{
    uint32_t source_seq;
    uint32_t sample_tick_us;
    float    axis[4];
    uint16_t controls;
    uint8_t  protocol;
    uint8_t  status;

    void Fill(const ::topic::remote_to::Message& msg);          // 从遥控消息填充
};

struct ImuFeedback
{
    uint32_t source_seq;
    uint32_t sample_tick_us;
    float    quaternion[4];
    float    gyro[3];
    float    accel[3];
    uint16_t flags;

    void Fill(const ::topic::imu_to::Message& msg);             // 从 IMU 消息填充
};

struct DjiMotorFeedback
{
    uint16_t id;
    uint16_t status;
    float    omega;
    float    current;

    void Fill(uint16_t slot, uint16_t status, float omega, float current);   // 按槽位填原始值
};
```

### 4.2 `topic/ecat_tx_pdo/ecat_tx_pdo.cpp`（新建）

三个实现，每个前面多行 Doxygen（`.cpp` 实现规范）。`RemoteFeedback::Fill` 里包含现在 `PackControls()` 的位打包：bit0 robot_ctrl、bit1 底盘 Spin、bit2 射击、bit3 装填、bit4 自瞄、bit5 超级电容、bit6~10 custom1~5，顺序与现版本逐位一致。

```cpp
#include "ecat_tx_pdo.hpp"

namespace topic::ecat_tx_pdo {

/**
 * @brief 用遥控消息填充 TxPDO 遥控反馈
 * @param msg 最近一帧遥控消息
 */
void RemoteFeedback::Fill(const ::topic::remote_to::Message& msg)
{
    using StartMode = ::topic::remote_to::StartMode;

    source_seq     = msg.version;
    sample_tick_us = msg.sample_us;

    axis[0] = msg.chassisx;
    axis[1] = msg.chassisy;
    axis[2] = msg.yaw;
    axis[3] = msg.pitch;

    const bool on[] {
        msg.robot_ctrl    == StartMode::On,
        msg.chassis_mode  == ::topic::remote_to::ChassisMode::Spin,
        msg.shoot_ctrl    == StartMode::On,
        msg.reload_ctrl   == StartMode::On,
        msg.autoaim_ctrl  == StartMode::On,
        msg.supercap_ctrl == StartMode::On,
        msg.custom1       == StartMode::On,
        msg.custom2       == StartMode::On,
        msg.custom3       == StartMode::On,
        msg.custom4       == StartMode::On,
        msg.custom5       == StartMode::On,
    };

    controls = 0;

    for (uint8_t i = 0; i < sizeof(on) / sizeof(on[0]); ++i) {
        controls |= static_cast<uint16_t>(on[i]) << i;
    }

    status = (msg.version != 0) ? 1u : 0u;
}

/**
 * @brief 用 IMU 消息填充 TxPDO IMU 反馈
 * @param msg 最近一帧 IMU 消息
 */
void ImuFeedback::Fill(const ::topic::imu_to::Message& msg)
{
    source_seq     = msg.version;
    sample_tick_us = msg.sample_us;

    std::memcpy(quaternion, msg.quaternion, sizeof(quaternion));
    std::memcpy(gyro,       msg.gyro,       sizeof(gyro));
    std::memcpy(accel,      msg.accel,      sizeof(accel));

    flags = (msg.version != 0) ? 1u : 0u;
}

/**
 * @brief 填充单个槽位的 DJI 电机反馈
 * @param slot    槽位号 0..3
 * @param status  状态位
 * @param omega   轮角速度 rad/s
 * @param current 实际电流 A
 */
void DjiMotorFeedback::Fill(uint16_t slot, uint16_t status, float omega, float current)
{
    this->id      = slot;
    this->status  = status;
    this->omega   = omega;
    this->current = current;
}

} // namespace topic::ecat_tx_pdo
```

需要 `#include <cstring>`（`memcpy`）。

### 4.3 `project/thread/ecat/trd_ecat.cpp`（瘦身）

删除整个 `PackControls()`。

`FillInputs()` 改成：

```cpp
static void FillInputs(PdoInputs& inputs)
{
    inputs = {};

    inputs.header.magic                 = kFeedbackMagic;
    inputs.header.proto_major           = kProtoMajor;
    inputs.header.proto_minor           = kProtoMinor;
    inputs.header.mcu_boot_id           = boot_id_;
    inputs.header.feedback_seq          = ++feedback_seq_;
    inputs.header.mcu_tick_us           = NowUs();
    inputs.header.accepted_host_session = accepted_session_;
    inputs.header.status_flags          = (accepted_session_ != 0) ? 1u : 0u;

    inputs.remote.Fill(remote_msg_);
    inputs.imu.Fill(imu_msg_);

    for (uint8_t slot = 0; slot < 4; ++slot)
    {
        const auto fb = instance::chassis::chassis_.Read(slot);

        inputs.motor_feedback[slot].Fill(slot, static_cast<uint16_t>(fb.flags & 0x0001u), fb.omega, fb.effort);
    }
}
```

`trd_ecat.cpp` 的 `#include "chassis.hpp"` 保留（循环里还要 `chassis_.Read()`）。

## 5. 执行步表

> **拆成 4 步，每次只执行一步。**
> 用户说"开始第 N 步" = 只改表格里那一个文件，改完停下报告，等"继续"。
> 不许一次做多步，不许跨步连带改（必要时见每步的「连带」栏）。
> **编译状态：4 步每一步做完工程都可编译，没有编不过的中间态。**

| 步 | 文件 | 动作 | 依赖前置 | 连带 |
|---|---|---|---|---|
| 1 | `topic/ecat_tx_pdo/ecat_tx_pdo.hpp` | 加 `#include "remote_to.hpp"` / `"imu_to.hpp"`；三个结构体各加 `Fill` 声明 | 无 | 声明未被调用，可编 |
| 2 | `topic/ecat_tx_pdo/ecat_tx_pdo.cpp`（新建） | 三个 `Fill` 实现（多行 Doxygen），`PackControls` 逻辑搬进 `RemoteFeedback::Fill` | 步 1 | 新 .cpp 未进构建，可编 |
| 3 | `topic/CMakeLists.txt` | `DUST_TPC_ECAT_TX_PDO` 块加 `target_sources(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ecat_tx_pdo/ecat_tx_pdo.cpp)` | 步 2 | 实现已编译但仍无调用，可编 |
| 4 | `project/thread/ecat/trd_ecat.cpp` | 删 `PackControls`；`FillInputs` 改为 `remote.Fill` / `imu.Fill` / 循环 `Fill` | 步 3 | 调用点切换，本步完成即全部落地 |

## 6. 各步 old → new

### 6.1 步 4 的 `trd_ecat.cpp` old（供对照）

```cpp
static uint16_t PackControls(const topic::remote_to::Message& msg)   // 整段删除
{
    ...
}

static void FillInputs(PdoInputs& inputs)
{
    ... 逐字段赋值 remote / imu / motor_feedback ...
}
```

new：见 §4.3。

## 7. 验证清单

- [ ] 步 1：`grep -n "void Fill" topic/ecat_tx_pdo/ecat_tx_pdo.hpp` 有 3 条。
- [ ] 步 2：`topic/ecat_tx_pdo/ecat_tx_pdo.cpp` 存在；三个实现前都有多行 Doxygen。
- [ ] 步 3：`grep -n "ecat_tx_pdo.cpp" topic/CMakeLists.txt` 有 1 条。
- [ ] 步 4：
  - `grep -n "PackControls" project/thread/ecat/trd_ecat.cpp` 为空；
  - `grep -n "Fill(" project/thread/ecat/trd_ecat.cpp` 有 3 处调用（remote / imu / motor）；
  - 用户编译通过；`PdoInputs` / `PdoOutputs` 的 256 B 断言不变。
- [ ] 行为不变：`controls` 位序、`axis[0..3]` 映射、`status` / `flags` 判定与改动前逐位一致。

## 8. 风险与注意

1. **结构体加成员函数不影响线格式**：仍是 `#pragma pack(1)` 布局、仍 trivially copyable，`sizeof` 断言与 memcpy 语义不变。
2. **依赖方向**：`topic/ecat_tx_pdo` 新增对 `framework/topic/remote_to`、`imu_to` 的 include（用户层 → 框架层，允许）；**不** include `modules/chassis`。
3. **bit 顺序必须逐位保持**：`controls` bit0~bit10 的语义与现版本一致，改完对照 §4.2 与旧 `PackControls` 核对。
4. **`Fill` 只写字段**，不做校验、不改状态、不做限幅；帧级校验仍在 `DecodeCommand` / 门面。
5. `trd_ecat.cpp` 仍保留 `FeedbackHeader` 的填充与 `#include "chassis.hpp"`。
