/**
 * @file imu_raw.hpp
 * @author qingyu
 * @brief 用户层 IMU：读 ICM42688P 的加速度/角速度，供 EtherCAT 直取
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>

#include "heater.hpp"
#include "icm42688p.hpp"
#include "imu_device_layer.hpp"
#include "thread.hpp"

namespace instance::imu {

/**
 * @brief 单帧原始量快照（与 TxPDO 的 ImuFeedback 同布局）
 */
struct Snapshot
{
    uint32_t seq;          // 读取计数，每读一帧 +1
    uint32_t tick_us;      // 本次读取时刻，MCU 本地 µs
    float    gyro[3];      // 角速度 rad/s
    float    accel[3];     // 加速度 m/s²
};

/**
 * @brief 只读 IMU：1 ms 采样线程 + 定长快照
 */
class Imu final
{
public:
    bool Init();                                       // 初始化 SPI 设备源
    bool Start(ThreadPrio prio = ThreadPrio::High);    // 启动采样线程
    const Snapshot& ReadAll() const { return snap_; }  // 最近一帧快照
    bool Ready() const { return ready_; }

private:
    static TaskResult Task(void* context);             // 单拍：读样 + 更新快照
    static bool       OnRetry(void* context);          // 读失败兜底：吞掉 Retry，不交给默认处置

    icm42688p::Icm42688p source_ {};
    heater::Heater       heater_ {};
    Sample               sample_ {};
    Snapshot             snap_   {};
    Thread<2048>         thread_ {};
    bool                 ready_  = false;
};

inline Imu imu_;                                       // 模块唯一实例

} // namespace instance::imu
