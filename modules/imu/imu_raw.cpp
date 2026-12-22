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
#include <zephyr/devicetree.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

extern "C" {
#include "hpm_soc.h"
#include "hpm_spi_drv.h"
}

#include "imu_raw.hpp"
#include "Init_entry.hpp"
#include "log.hpp"

namespace instance::imu {

namespace {

constexpr uint32_t kFailLogMs = 1000;      // 读失败日志节流

const struct spi_dt_spec kImuSpi = SPI_DT_SPEC_GET(DT_ALIAS(imu_spi), SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPOL | SPI_MODE_CPHA);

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

Imu::Imu() : source_(icm42688p::Icm42688p::Builder().Spi(&kImuSpi).AccelOdr(icm42688p::Odr::Hz1600).GyroOdr(icm42688p::Odr::Hz1600).Build()) {}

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

    k_sem_init(&tick_sem_, 0, 1);
    k_timer_init(&tick_timer_, OnTick, nullptr);
    k_timer_user_data_set(&tick_timer_, this);

    ready_ = true;
    return true;
}

/**
 * @brief 1 ms 周期定时器回调：唤醒采样线程
 * @param timer 定时器实例
 */
void Imu::OnTick(k_timer* timer)
{
    auto* self = static_cast<Imu*>(k_timer_user_data_get(timer));
    if (self != nullptr) {
        k_sem_give(&self->tick_sem_);
    }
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

    k_timer_start(&tick_timer_, K_MSEC(1), K_MSEC(1));

    thread_.Start(Task, K_NO_WAIT, prio, this, "imu_raw", { OnRetry });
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

    k_sem_take(&self->tick_sem_, K_FOREVER);

    const uint32_t t0 = NowUs();

    // 1kHz 运行期直读 HPM_SPI3 寄存器，绕过 Zephyr spi_transceive_dt 锁与信号量开销
    spi_control_config_t ctrl {};
    spi_master_get_default_control_config(&ctrl);
    ctrl.common_config.trans_mode = spi_trans_write_read_together;

    uint8_t tx_motion[13] {};
    uint8_t rx_motion[13] {};
    tx_motion[0] = 0x0C | 0x80;                         // kAccXH | kReadFlag

    if (spi_transfer(HPM_SPI3, &ctrl, nullptr, nullptr, tx_motion, sizeof(tx_motion), rx_motion, sizeof(rx_motion)) != status_success)
    {
        static uint32_t last_log_ms = 0;
        const  uint32_t now = k_uptime_get_32();

        if (now - last_log_ms >= kFailLogMs) {
            last_log_ms = now;
            DUST_LOG_WRN("imu_raw: spi3 reg read failed");
        }

        return TaskResult::Retry;
    }

    constexpr float kAccelSens = (16.0f / 32768.0f)   * 9.8f;
    constexpr float kGyroSens  = (2000.0f / 32768.0f) * 0.017453292519943295f;
    const uint8_t* m = &rx_motion[1];

    for (uint8_t axis = 0; axis < 3; ++axis) 
	{
        const int16_t a = static_cast<int16_t>((static_cast<uint16_t>(m[axis * 2]) << 8) | m[axis * 2 + 1]);
        const int16_t g = static_cast<int16_t>((static_cast<uint16_t>(m[6 + axis * 2]) << 8) | m[6 + axis * 2 + 1]);
        self->sample_.accel[axis] = static_cast<float>(a) * kAccelSens;
        self->sample_.gyro[axis]  = static_cast<float>(g) * kGyroSens;
    }

    static uint32_t heater_div = 0;
	
    if (++heater_div >= 10) 
	{
        heater_div = 0;
        uint8_t tx_temp[3] { 0x22 | 0x80, 0, 0 };       // kTempH | kReadFlag
        uint8_t rx_temp[3] {};
        if (spi_transfer(HPM_SPI3, &ctrl, nullptr, nullptr, tx_temp, sizeof(tx_temp), rx_temp, sizeof(rx_temp)) == status_success) {
            const int16_t raw_temp = static_cast<int16_t>((static_cast<uint16_t>(rx_temp[1]) << 8) | rx_temp[2]);
            self->sample_.temp = static_cast<float>(raw_temp) / 132.48f + 25.0f;
            self->heater_.Update(self->sample_.temp);
        }
    }

    const uint32_t tick_us = NowUs();
    const uint32_t read_us = tick_us - t0;
    self->last_read_us_ = read_us;
    if (read_us > self->max_read_us_) {
        self->max_read_us_ = read_us;
    }

    const unsigned int key = irq_lock();
	{
		self->snap_.seq++;
    	self->snap_.tick_us = tick_us;
    	std::memcpy(self->snap_.gyro,  self->sample_.gyro,  sizeof(self->snap_.gyro));
    	std::memcpy(self->snap_.accel, self->sample_.accel, sizeof(self->snap_.accel));
	}
    irq_unlock(key);

    // 若本拍耗时超过 1 ms 导致下一拍信号量已提前就绪，清零等待下一整拍，防止 Highest 线程连续空转饿死低优先级线程
    if (k_sem_count_get(&self->tick_sem_) > 0) {
        k_sem_reset(&self->tick_sem_);
    }

    return TaskResult::Continue;
}

} // namespace instance::imu

namespace {

/**
 * @brief 初始化用户层 IMU
 * @return true=成功
 */
bool thread_init()
{
    return instance::imu::imu_.Init();
}

/**
 * @brief 启动用户层 IMU 采样线程
 * @return true=成功
 */
bool thread_start()
{
    return instance::imu::imu_.Start(ThreadPrio::Highest);
}

} // namespace

REGISTER_INIT(thread_init, EarlyInit, High, HaltOnFail, nullptr, "imu_raw_init");
REGISTER_THREAD(thread_start, EarlyThread, ContinueOnFail, "imu_raw_start");
