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
#include "icm42688p_hxy.hpp"
#include "imu_types.hpp"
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
    Imu();
    bool Init();                                       		// 初始化 SPI 设备源

    bool Start(ThreadPrio prio = ThreadPrio::VeryHigh); 	// 启动采样线程

    const Snapshot& ReadAll() const { return snap_; }  		// 最近一帧快照（仅单线程/同优先级直读）

    void ReadSnapshot(Snapshot& out) const             		// 线程安全读取快照副本
    {
        const unsigned int key = irq_lock();
        out = snap_;
        irq_unlock(key);
    }
    bool Ready() const { return ready_; }
    void SetScale(const ImuScaleData& scale) { scale_ = scale; }
    const ImuScaleData& Scale() const { return scale_; }

private:
    icm42688p_hxy::Icm42688pHxy source_;
    heater::Heater              heater_     {};
    ImuScaleData                scale_      {};

    imu_dev::PhysicalSample sample_     {};
    Snapshot                snap_       {};

    k_timer                 tick_timer_ {};
    k_sem                   tick_sem_   {};
    k_sem                   dma_sem_    {};

    Thread<2048>            thread_     {};
    bool                    ready_      = false;
    bool                    dma_ready_  = false;

	static void       OnTick(k_timer* timer);          		// 1 ms 定时器回调：释放信号量
    static void       OnDmaRxDone(const struct device* dev, void* user_data, uint32_t channel, int status);
    static bool       OnRetry(void* context);          		// 读失败兜底：吞掉 Retry，不交给默认处置

    bool              TransferDma(const uint8_t* tx, uint8_t* rx, uint32_t len);
    static TaskResult Task(void* context);             		// 单拍：等待节拍 + 读样 + 更新快照
};

inline Imu imu_;                                       // 模块唯一实例

} // namespace instance::imu
