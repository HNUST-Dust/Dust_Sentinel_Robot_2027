/**
 * @file feeder.cpp
 * @author qingyu
 * @brief 拨弹盘单电机（CAN0，C610 0x204）CAN 接收装配与反馈快照
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include <cstring>
#include <zephyr/kernel.h>

#include "feeder.hpp"
#include "trd_can_tx.hpp"
#include "Irq_handlers.hpp"
#include "Init_entry.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "to_can_tx.hpp"

namespace instance::feeder {

namespace {

constexpr float    kGearRatio = 36.0f;    // M2006 / C610 标准减速比
constexpr uint16_t kCtrlId    = 0x200;    // DJI 控制帧 ID

} // namespace

/**
 * @brief 配置拨弹盘 C610 电机；CAN0 的初始化与发送在 can_tx 线程
 * @return true=成功
 */
bool Feeder::Init()
{
    DjiC610::Config cfg {};

    cfg.rx_id         = kRxId;
    cfg.gearbox_ratio = kGearRatio;

    motor_.Init(cfg);
    ready_ = true;

    DUST_LOG_INF("feeder: motor ready (CAN0 id=0x%03x)", kRxId);
    return true;
}

/**
 * @brief 维护并按 PDO 布局返回反馈快照
 * @return 反馈快照引用
 */
const Feeder::Feedback& Feeder::Read()
{
    const uint32_t last_cyc = last_rx_us_;
    const int32_t  diff_cyc = static_cast<int32_t>(k_cycle_get_32() - last_cyc);
    constexpr int32_t kOnlineCyc = static_cast<int32_t>(kOnlineAgeMs * (CONFIG_SYS_CLOCK_HW_CYCLES_PER_SEC / 1000U));
    const bool     online   = ready_ && (last_cyc != 0U) && (diff_cyc < kOnlineCyc);
    const auto     snap    = motor_.ReadAll();

    fb_.status  = online;
    fb_.omega   = snap.omega;
    fb_.current = snap.current;

    return fb_;
}

/**
 * @brief CAN 接收分发：更新电机快照与在线时间戳
 * @param data 8 字节反馈数据
 */
__attribute__((section(".isr")))
void Feeder::OnRx(uint8_t* data)
{
    if (!ready_) {
        return;
    }

    motor_.CanCpltRxCallback(data);
    last_rx_us_ = k_cycle_get_32();
}

/**
 * @brief 发布一帧 0x200 控制命令到 CAN0（写入第 4 槽对应 0x204）
 * @param current_raw 拨弹盘目标电流原始值
 */
__attribute__((section(".isr")))
void Feeder::Publish(int16_t current_raw)
{
    if (!ready_) {
        return;
    }

    topic::to_can_tx::Message msg {};

    msg.tx_id   = kCtrlId;
    msg.version = ++tx_version_;
    std::memset(msg.data, 0, sizeof(msg.data));

    constexpr int16_t kMaxRaw = 10000;
    if (current_raw >  kMaxRaw) current_raw =  kMaxRaw;
    if (current_raw < -kMaxRaw) current_raw = -kMaxRaw;

    const uint16_t v = static_cast<uint16_t>(current_raw);
    msg.data[kFrameSlot * 2]     = static_cast<uint8_t>(v >> 8);
    msg.data[kFrameSlot * 2 + 1] = static_cast<uint8_t>(v & 0xFFU);

    thread::can::SendFast(&user_can0_msgq, kCtrlId, msg.data, msg.version, true);
}

} // namespace instance::feeder

namespace {

/**
 * @brief 初始化拨弹盘电机装配
 * @return true=成功
 */
bool feeder_init()
{
    return instance::feeder::feeder_.Init();
}

} // namespace

CAN_RX_HANDLER(USER_RX_CAN0, instance::feeder::Feeder::kRxId, [](uint8_t* data) { instance::feeder::feeder_.OnRx(data); });

static void CmdFeeder(uint8_t* args)
{
    (void)args;
    const auto& fb = instance::feeder::feeder_.Read();
    DUST_LOG_RAW("feeder: st=%u omg=%.2f cur=%.2f",
        static_cast<unsigned>(fb.status),
        static_cast<double>(fb.omega),
        static_cast<double>(fb.current));
}

REGISTER_SHELL_CMD("feeder", "show feeder motor status", CmdFeeder);

REGISTER_INIT(feeder_init, PreInit, High, HaltOnFail, nullptr, "feeder_init");
