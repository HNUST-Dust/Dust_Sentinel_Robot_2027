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
#include <zephyr/drivers/dma.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/kernel.h>

extern "C" {

#include "hpm_dmamux_src.h"
#include "hpm_soc.h"
#include "hpm_spi_drv.h"

}

#include "imu_raw.hpp"
#include "Init_entry.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"

namespace instance::imu {

namespace {

constexpr uint32_t kFailLogMs = 1000;      // 读失败日志节流
constexpr uint32_t kDmaRxCh   = 4U;        // HDMA 空闲通道（0..3 被 UART0/UART5 占用）
constexpr uint32_t kDmaTxCh   = 5U;

const struct device* kHdmaDev = DEVICE_DT_GET(DT_NODELABEL(hdma));

// 静态 DMA 缓冲置于 AHB_SRAM（PMA non-cacheable 且 HDMA 可访问），禁止放栈或 DLM
// 注意：AHB_SRAM 为 NOLOAD，非零命令字节须在 Init() 中显式写入
__attribute__((section("AHB_SRAM"), aligned(32))) uint8_t g_tx_motion[13];
__attribute__((section("AHB_SRAM"), aligned(32))) uint8_t g_rx_motion[13];
__attribute__((section("AHB_SRAM"), aligned(32))) uint8_t g_tx_temp[3];
__attribute__((section("AHB_SRAM"), aligned(32))) uint8_t g_rx_temp[3];

spi_control_config_t g_spi_dma_ctrl {};

struct dma_config    g_dma_rx_cfg   {};
dma_block_config     g_dma_rx_blk   {};
struct dma_config    g_dma_tx_cfg   {};
dma_block_config     g_dma_tx_blk   {};
volatile int         g_dma_rx_stat  = 0;

const struct spi_dt_spec kImuSpi = SPI_DT_SPEC_GET(DT_ALIAS(imu_spi), SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPOL | SPI_MODE_CPHA);

// 默认比例因子（HXY ACC_RANGE=0x03 已按官网中文规格书 ±32g 换算，个体误差后续用 SetScale 标定）
constexpr ImuScaleData kDefaultScale
{
    .gyro_scale  = { 1.0f, 1.0f, 1.0f },
    .accel_scale = { 1.0f, 1.0f, 1.0f },
};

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

Imu::Imu() : source_(icm42688p_hxy::Icm42688pHxy::Builder().Spi(&kImuSpi).AccelOdr(icm42688p_hxy::Odr::Hz1600).GyroOdr(icm42688p_hxy::Odr::Hz1600).Build()) {}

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

    scale_ = kDefaultScale;

    std::memset(g_tx_motion, 0, sizeof(g_tx_motion));
    std::memset(g_rx_motion, 0, sizeof(g_rx_motion));
    std::memset(g_tx_temp,   0, sizeof(g_tx_temp));
    std::memset(g_rx_temp,   0, sizeof(g_rx_temp));
    g_tx_motion[0] = 0x0C | 0x80; // kAccXH | kReadFlag
    g_tx_temp[0]   = 0x22 | 0x80; // kTempH | kReadFlag

    k_sem_init(&tick_sem_, 0, 1);
    k_sem_init(&dma_sem_,  0, 1);
    k_timer_init(&tick_timer_, OnTick, nullptr);
    k_timer_user_data_set(&tick_timer_, this);

    spi_master_get_default_control_config(&g_spi_dma_ctrl);
    g_spi_dma_ctrl.common_config.trans_mode    = spi_trans_write_read_together;
    g_spi_dma_ctrl.common_config.tx_dma_enable = true;
    g_spi_dma_ctrl.common_config.rx_dma_enable = true;

    if (device_is_ready(kHdmaDev)) {
        g_dma_rx_blk.source_address  	 = reinterpret_cast<uint32_t>(&HPM_SPI3->DATA);
        g_dma_rx_blk.dest_address    	 = reinterpret_cast<uint32_t>(g_rx_motion);
        g_dma_rx_blk.block_size      	 = sizeof(g_rx_motion);
        g_dma_rx_blk.source_addr_adj 	 = DMA_ADDR_ADJ_NO_CHANGE;
        g_dma_rx_blk.dest_addr_adj   	 = DMA_ADDR_ADJ_INCREMENT;

        g_dma_rx_cfg.dma_slot            = HPM_DMA_SRC_SPI3_RX;
        g_dma_rx_cfg.channel_direction   = PERIPHERAL_TO_MEMORY;
        g_dma_rx_cfg.source_data_size    = 1U;
        g_dma_rx_cfg.dest_data_size      = 1U;
        g_dma_rx_cfg.source_burst_length = 1U;
        g_dma_rx_cfg.dest_burst_length   = 1U;
        g_dma_rx_cfg.block_count         = 1U;
        g_dma_rx_cfg.head_block          = &g_dma_rx_blk;
        g_dma_rx_cfg.dma_callback        = OnDmaRxDone;
        g_dma_rx_cfg.user_data           = this;

        g_dma_tx_blk.source_address  	 = reinterpret_cast<uint32_t>(g_tx_motion);
        g_dma_tx_blk.dest_address    	 = reinterpret_cast<uint32_t>(&HPM_SPI3->DATA);
        g_dma_tx_blk.block_size      	 = sizeof(g_tx_motion);
        g_dma_tx_blk.source_addr_adj 	 = DMA_ADDR_ADJ_INCREMENT;
        g_dma_tx_blk.dest_addr_adj   	 = DMA_ADDR_ADJ_NO_CHANGE;

        g_dma_tx_cfg.dma_slot            = HPM_DMA_SRC_SPI3_TX;
        g_dma_tx_cfg.channel_direction   = MEMORY_TO_PERIPHERAL;
        g_dma_tx_cfg.source_data_size    = 1U;
        g_dma_tx_cfg.dest_data_size      = 1U;
        g_dma_tx_cfg.source_burst_length = 1U;
        g_dma_tx_cfg.dest_burst_length   = 1U;
        g_dma_tx_cfg.block_count         = 1U;
        g_dma_tx_cfg.head_block          = &g_dma_tx_blk;
        g_dma_tx_cfg.dma_callback        = [](const struct device*, void*, uint32_t, int) {};
        g_dma_tx_cfg.user_data           = nullptr;

        if (dma_config(kHdmaDev, kDmaRxCh, &g_dma_rx_cfg) == 0 && dma_config(kHdmaDev, kDmaTxCh, &g_dma_tx_cfg) == 0) {
            dma_ready_ = true;
            DUST_LOG_INF("imu_raw: spi3 hdma ready (rx=ch%u tx=ch%u)", kDmaRxCh, kDmaTxCh);
        } else {
            DUST_LOG_WRN("imu_raw: spi3 hdma config failed, fallback to polling");
        }
    }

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
 * @brief HDMA RX 完成回调（ISR 上下文）：唤醒 imu_raw 线程
 */
__attribute__((section(".isr")))
void Imu::OnDmaRxDone(const struct device* dev, void* user_data, uint32_t channel, int status)
{
    (void)dev;
    (void)channel;
	
    auto* self = static_cast<Imu*>(user_data);
    g_dma_rx_stat = status;

    if (self != nullptr) {
        k_sem_give(&self->dma_sem_);
    }
}

/**
 * @brief 通过 HDMA 完成一次 SPI3 全双工收发（CPU 阻塞在信号量上不忙等）
 */
__attribute__((section(".isr")))
bool Imu::TransferDma(const uint8_t* tx, uint8_t* rx, uint32_t len)
{
    if (!dma_ready_) {
        return false;
    }

    static uint32_t last_err_ms = 0;
    auto log_err = [&](const char* step, int code) {
        const uint32_t now = k_uptime_get_32();
        if (now - last_err_ms >= kFailLogMs) {
            last_err_ms = now;
            DUST_LOG_WRN("imu_raw: hdma fail step=%s code=%d st=0x%x", step, code, static_cast<unsigned>(HPM_SPI3->STATUS));
        }
    };

    if (spi_is_active(HPM_SPI3)) {
        log_err("busy", -EBUSY);
        return false;
    }

    k_sem_reset(&dma_sem_);
    g_dma_rx_stat = -EIO;

    int ret = dma_reload(kHdmaDev, kDmaRxCh, reinterpret_cast<uint32_t>(&HPM_SPI3->DATA), reinterpret_cast<uint32_t>(rx), len);
    if (ret != 0) {
        log_err("rx_reload", ret);
        dma_config(kHdmaDev, kDmaRxCh, &g_dma_rx_cfg);
        return false;
    }
    ret = dma_reload(kHdmaDev, kDmaTxCh, reinterpret_cast<uint32_t>(tx), reinterpret_cast<uint32_t>(&HPM_SPI3->DATA), len);
    if (ret != 0) {
        log_err("tx_reload", ret);
        dma_config(kHdmaDev, kDmaTxCh, &g_dma_tx_cfg);
        return false;
    }

    ret = dma_start(kHdmaDev, kDmaTxCh);
    if (ret == 0) {
        ret = dma_start(kHdmaDev, kDmaRxCh);
    }
    if (ret != 0) {
        log_err("start", ret);
        dma_stop(kHdmaDev, kDmaTxCh);
        dma_stop(kHdmaDev, kDmaRxCh);
        dma_config(kHdmaDev, kDmaRxCh, &g_dma_rx_cfg);
        dma_config(kHdmaDev, kDmaTxCh, &g_dma_tx_cfg);
        return false;
    }

    const hpm_stat_t sstat = spi_setup_dma_transfer(HPM_SPI3, &g_spi_dma_ctrl, nullptr, nullptr, len, len);
    if (sstat != status_success) {
        log_err("spi_setup", static_cast<int>(sstat));
        dma_stop(kHdmaDev, kDmaTxCh);
        dma_stop(kHdmaDev, kDmaRxCh);
        dma_config(kHdmaDev, kDmaRxCh, &g_dma_rx_cfg);
        dma_config(kHdmaDev, kDmaTxCh, &g_dma_tx_cfg);
        return false;
    }

    ret = k_sem_take(&dma_sem_, K_MSEC(2));
    if (ret != 0 || g_dma_rx_stat != 0) {
        log_err(ret != 0 ? "timeout" : "rx_stat", ret != 0 ? ret : g_dma_rx_stat);
        spi_disable_dma(HPM_SPI3, spi_tx_dma_enable | spi_rx_dma_enable);
        dma_stop(kHdmaDev, kDmaTxCh);
        dma_stop(kHdmaDev, kDmaRxCh);
        dma_config(kHdmaDev, kDmaRxCh, &g_dma_rx_cfg);
        dma_config(kHdmaDev, kDmaTxCh, &g_dma_tx_cfg);
        return false;
    }

    while (spi_is_active(HPM_SPI3)) {
    }
    spi_disable_dma(HPM_SPI3, spi_tx_dma_enable | spi_rx_dma_enable);
    return true;
}

/**
 * @brief 任务单拍：读一帧并更新快照
 * @param context Imu 实例
 * @return Continue=正常；Retry=读失败
 */
__attribute__((section(".isr")))
TaskResult Imu::Task(void* context)
{
    auto* self = static_cast<Imu*>(context);

    k_sem_take(&self->tick_sem_, K_FOREVER);

    // 1kHz 运行期优先走 SPI3 HDMA 全双工传输，传输期间释放 CPU，不忙等
    if (!self->TransferDma(g_tx_motion, g_rx_motion, sizeof(g_tx_motion)))
    {
        static uint32_t last_log_ms = 0;
        const  uint32_t now = k_uptime_get_32();

        if (now - last_log_ms >= kFailLogMs) {
            last_log_ms = now;
            DUST_LOG_WRN("imu_raw: spi3 hdma read failed");
        }

        return TaskResult::Retry;
    }

    // HXY 中文规格书：ACC_RANGE=0x03 对应 ±32g (1024 LSB/g, 0.976 mg/LSB)
    constexpr float   kAccelSens = (32.0f / 32768.0f)   * 9.8f;
    constexpr float   kGyroSens  = (2000.0f / 32768.0f) * 0.017453292519943295f;
    const    uint8_t* m = &g_rx_motion[1];

    for (uint8_t axis = 0; axis < 3; ++axis) 
	{
        const int16_t a = static_cast<int16_t>((static_cast<uint16_t>(m[axis * 2]) << 8) | m[axis * 2 + 1]);
        const int16_t g = static_cast<int16_t>((static_cast<uint16_t>(m[6 + axis * 2]) << 8) | m[6 + axis * 2 + 1]);
        self->sample_.accel[axis] = static_cast<float>(a) * kAccelSens * self->scale_.accel_scale[axis];
        self->sample_.gyro[axis]  = static_cast<float>(g) * kGyroSens  * self->scale_.gyro_scale[axis];
    }

    static uint32_t heater_div = 0;
	
    if (++heater_div >= 50) 
	{
        heater_div = 0;
        if (self->TransferDma(g_tx_temp, g_rx_temp, sizeof(g_tx_temp))) {
            const int16_t raw_temp = static_cast<int16_t>((static_cast<uint16_t>(g_rx_temp[1]) << 8) | g_rx_temp[2]);
            // HXY 规格书温度公式：raw / 512 + 23
            self->sample_.temp = static_cast<float>(raw_temp) / 512.0f + 23.0f;
            self->heater_.Update(self->sample_.temp);
        }
    }

    const uint32_t tick_us = NowUs();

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

static void CmdImu(uint8_t* args)
{
    (void)args;
    instance::imu::Snapshot snap {};
    instance::imu::imu_.ReadSnapshot(snap);
    DUST_LOG_RAW("imu: ready=%u seq=%u tick=%uus gyro=(%.3f,%.3f,%.3f) acc=(%.3f,%.3f,%.3f)",
        static_cast<unsigned>(instance::imu::imu_.Ready()),
        static_cast<unsigned>(snap.seq),
        static_cast<unsigned>(snap.tick_us),
        static_cast<double>(snap.gyro[0]),
        static_cast<double>(snap.gyro[1]),
        static_cast<double>(snap.gyro[2]),
        static_cast<double>(snap.accel[0]),
        static_cast<double>(snap.accel[1]),
        static_cast<double>(snap.accel[2]));
}

REGISTER_SHELL_CMD("imu", "show IMU snapshot status", CmdImu);

REGISTER_INIT(thread_init, EarlyInit, High, HaltOnFail, nullptr, "imu_raw_init");
REGISTER_THREAD(thread_start, EarlyThread, ContinueOnFail, "imu_raw_start");
