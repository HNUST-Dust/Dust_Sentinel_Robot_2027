/**
 * @file friction.cpp
 * @author qingyu
 * @brief 摩擦轮双电机（CAN3，0x201 / 0x202）CAN 接收装配与反馈快照
 * @version 0.1
 * @date 2026-12-21
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include <zephyr/kernel.h>

#include "friction.hpp"
#include "trd_can_tx.hpp"
#include "dji_group.hpp"
#include "Irq_handlers.hpp"
#include "Init_entry.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "to_can_tx.hpp"

namespace instance::friction {

namespace {

constexpr float kGearRatio   = 1.0f;    // 摩擦轮直驱减速比
constexpr float kWheelRadius = 1.0f;    // 默认半径

} // namespace

/**
 * @brief 配置两颗 DJI 摩擦轮电机模板组；CAN3 的初始化与发送在 can_tx 线程
 * @return true=成功
 */
bool Friction::Init()
{
    DjiGroup<DjiC620, kCount>::Config cfg {};

    cfg.rx_id_base    = kRxIdBase;
    cfg.tx_queue      = &user_can3_msgq;
    cfg.gearbox_ratio = kGearRatio;
    cfg.wheel_r       = kWheelRadius;
    cfg.online_age_ms = kOnlineAgeMs;

    if (!motors_.Init(cfg)) {
        return false;
    }

    DUST_LOG_INF("friction: motors ready");

    return true;
}

/**
 * @brief 读取指定槽的反馈快照
 * @param slot 槽位 0–1
 * @return 反馈；槽位非法或未初始化时全零、不在线
 */
Friction::Feedback Friction::Read(uint8_t slot) const
{
    return (slot < kCount) ? fb_[slot] : Feedback {};
}

/**
 * @brief 维护并按快照布局返回整组快照
 * @return 两槽快照数组的引用
 */
__attribute__((section(".isr")))
const Friction::Feedback (&Friction::ReadAll())[Friction::kCount]
{
    for (uint8_t slot = 0; slot < kCount; ++slot)
    {
        const auto snap = motors_.Read(slot);

        fb_[slot].status  = motors_.Online(slot);
        fb_[slot].omega   = snap.omega;
        fb_[slot].current = snap.current;
    }

    return fb_;
}

/**
 * @brief 距该槽最近一次反馈的时间
 * @param slot 槽位 0–1
 * @return ms，饱和 0xFFFF
 */
uint16_t Friction::AgeMs(uint8_t slot) const
{
    return motors_.AgeMs(slot);
}

/**
 * @brief 整组在线位图
 * @return bit i = 槽 i 在线
 */
uint8_t Friction::OnlineMask() const
{
    return motors_.OnlineMask();
}

/**
 * @brief CAN 接收分发：更新对应槽的电机快照
 * @param slot 槽位 0–1
 * @param data 8 字节反馈数据
 */
__attribute__((section(".isr")))
void Friction::OnRx(uint8_t slot, uint8_t* data)
{
    motors_.OnRx(slot, data);
}

/**
 * @brief 发布一帧 0x200 电流命令到 CAN3
 * @param current 两颗摩擦轮电流原始值，槽 0–1
 */
__attribute__((section(".isr")))
void Friction::Publish(const int16_t (&current)[kCount])
{
    uint8_t data[8] {};
    for (uint8_t i = 0; i < kCount; ++i) {
        const uint16_t v = static_cast<uint16_t>(current[i]);
        data[i * 2]     = static_cast<uint8_t>(v >> 8);
        data[i * 2 + 1] = static_cast<uint8_t>(v & 0xFFU);
    }
    thread::can::SendFast(&user_can3_msgq, 0x200, data, 0, true);
}

} // namespace instance::friction

namespace {

/**
 * @brief 初始化摩擦轮电机装配
 * @return true=成功
 */
bool friction_init()
{
    return instance::friction::friction_.Init();
}

} // namespace

CAN_RX_HANDLER(USER_RX_CAN3, instance::friction::Friction::kRxIdBase + 0, [](uint8_t* data) { instance::friction::friction_.OnRx(0, data); });
CAN_RX_HANDLER(USER_RX_CAN3, instance::friction::Friction::kRxIdBase + 1, [](uint8_t* data) { instance::friction::friction_.OnRx(1, data); });

static void CmdFriction(uint8_t* args)
{
    (void)args;
    const auto& fb = instance::friction::friction_.ReadAll();
    DUST_LOG_RAW("friction: online_mask=0x%x", static_cast<unsigned>(instance::friction::friction_.OnlineMask()));
    for (uint8_t i = 0; i < instance::friction::Friction::kCount; ++i) {
        DUST_LOG_RAW("  [%u] st=%u age=%ums omg=%.2f cur=%.2f",
            static_cast<unsigned>(i),
            static_cast<unsigned>(fb[i].status),
            static_cast<unsigned>(instance::friction::friction_.AgeMs(i)),
            static_cast<double>(fb[i].omega),
            static_cast<double>(fb[i].current));
    }
}

REGISTER_SHELL_CMD("friction", "show friction motor status", CmdFriction);

REGISTER_INIT(friction_init, PreInit, High, HaltOnFail, nullptr, "friction_init");
