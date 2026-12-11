/**
 * @file imu_raw.cpp
 * @author qingyu
 * @brief 用户层 IMU 实现：设备源初始化与 1 ms 采样
 * @version 0.1
 * @date 2026-12-11
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstring>
#include <zephyr/kernel.h>

#include "imu_raw.hpp"
#include "Init_entry.hpp"
#include "log.hpp"

namespace instance::imu {

namespace {

constexpr uint32_t kFailLogMs = 1000;      // 读失败日志节流

// 加热控温参数（与 trd_imu 原值一致）
constexpr heater::Config kHeater
{
    .target_temp = 40.0f,
    .duty_min    = 0.0f,
    .duty_max    = 0.95f,

    .pid  {
        .kp      = 0.19f,
        .ki      = 0.03f,
        .kd      = 0.0005f,
        .iOutMax = 0.5f,
        .outMax  = 0.95f,
        .dt      = 0.001f,
    },
};

uint32_t NowUs()
{
    return static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));
}

} // namespace

/**
 * @brief 初始化 ICM42688P 设备源
 * @return true=成功
 */
bool Imu::Init()
{
    if (!source_.Init()) {
        DUST_LOG_ERR("imu_raw: source init failed err=%d", static_cast<int>(source_.LastError()));
        return false;
    }

    if (!heater_.Init(kHeater)) {
        DUST_LOG_ERR("imu_raw: heater init failed");
        return false;
    }

    // flash 有校准数据则加载，顺序与 ImuManager::Init 一致
    source_.LateInit();

    ready_ = true;
    return true;
}

/**
 * @brief 启动 1 ms 采样线程
 * @param prio 线程优先级
 * @return true=成功
 */
bool Imu::Start(ThreadPrio prio)
{
    if (!ready_) {
        return false;
    }

    thread_.Start(Task, K_MSEC(1), prio, this, "imu_raw", { OnRetry });
    return true;
}

/**
 * @brief Retry 钩子：读失败属常态，恒返回 true 重进任务，不让默认处置杀线程
 * @param context Imu 实例
 * @return true=继续运行
 */
bool Imu::OnRetry(void* context)
{
    (void)context;
    return true;
}

/**
 * @brief 任务单拍：读一帧并更新快照
 * @param context Imu 实例
 * @return Continue=正常；Retry=读失败
 */
TaskResult Imu::Task(void* context)
{
    auto* self = static_cast<Imu*>(context);

    if (!self->source_.Read(self->sample_)) 
	{
        static uint32_t last_log_ms = 0;
        const  uint32_t now = k_uptime_get_32();

        if (now - last_log_ms >= kFailLogMs) {
            last_log_ms = now;
            DUST_LOG_WRN("imu_raw: read failed err=%d", static_cast<int>(self->source_.LastError()));
        }

        return TaskResult::Retry;
    }

    self->heater_.Update(self->sample_.temp);

    self->snap_.seq++;
    self->snap_.tick_us = NowUs();
    std::memcpy(self->snap_.gyro,  self->sample_.gyro,  sizeof(self->snap_.gyro));
    std::memcpy(self->snap_.accel, self->sample_.accel, sizeof(self->snap_.accel));

    return TaskResult::Continue;
}

} // namespace instance::imu

namespace {

/**
 * @brief 初始化用户层 IMU
 * @return true=成功
 */
bool imu_raw_init()
{
    return instance::imu::imu_.Init();
}

/**
 * @brief 启动用户层 IMU 采样线程
 * @return true=成功
 */
bool imu_raw_start()
{
    return instance::imu::imu_.Start(ThreadPrio::High);
}

} // namespace

REGISTER_INIT(imu_raw_init, EarlyInit, High, HaltOnFail, nullptr, "imu_raw_init");
REGISTER_THREAD(imu_raw_start, EarlyThread, ContinueOnFail, "imu_raw_start");
