/**
 * @file chassis.cpp
 * @author qingyu
 * @brief 底盘四电机（C620）CAN 接收装配与反馈快照
 * @version 0.2
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include <zephyr/kernel.h>

#include "chassis.hpp"
#include "dji_group.hpp"
#include "Irq_handlers.h"
#include "Init_entry.hpp"
#include "log.hpp"
#include "to_can_tx.hpp"

namespace instance::chassis {

namespace {

constexpr float kGearRatio   = 3591.0f / 187.0f;    // C620 减速比
constexpr float kWheelRadius = 0.285f;              // 轮半径 m

} // namespace

/**
 * @brief 配置四颗 C620 模板组；CAN1 的初始化与发送在 can_tx 线程
 * @return true=成功
 */
bool Chassis::Init()
{
    DjiGroup<DjiC620, kWheelCount>::Config cfg {};

    cfg.rx_id_base    = kRxIdBase;
    cfg.tx_queue      = &user_can1_msgq;
    cfg.gearbox_ratio = kGearRatio;
    cfg.wheel_r       = kWheelRadius;
    cfg.online_age_ms = kOnlineAgeMs;

    if (!motors_.Init(cfg)) {
        return false;
    }

    DUST_LOG_INF("chassis: motors ready");

    return true;
}

/**
 * @brief 读取指定槽的反馈快照
 * @param slot 槽位 0–3
 * @return 反馈；槽位非法或未初始化时全零、不在线
 */
Chassis::Feedback Chassis::Read(uint8_t slot) const
{
    return (slot < kWheelCount) ? fb_[slot] : Feedback {};
}

/**
 * @brief 维护并按 PDO 布局返回整组快照
 * @return 四槽快照数组的引用
 */
const Chassis::Feedback (&Chassis::ReadAll())[Chassis::kWheelCount]
{
    for (uint8_t slot = 0; slot < kWheelCount; ++slot)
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
 * @param slot 槽位 0–3
 * @return ms，饱和 0xFFFF
 */
uint16_t Chassis::AgeMs(uint8_t slot) const
{
    return motors_.AgeMs(slot);
}

/**
 * @brief 整组在线位图
 * @return bit i = 槽 i 在线
 */
uint8_t Chassis::OnlineMask() const
{
    return motors_.OnlineMask();
}

/**
 * @brief CAN 接收分发：更新对应槽的电机快照
 * @param slot 槽位 0–3
 * @param data 8 字节反馈数据
 */
void Chassis::OnRx(uint8_t slot, uint8_t* data)
{
    motors_.OnRx(slot, data);
}

/**
 * @brief 发布一帧 0x200 电流命令
 * @param current 四轮电流原始值，槽 0–3
 */
void Chassis::Publish(const int16_t (&current)[kWheelCount])
{
    motors_.PublishRaw(current);

    // C620：raw ±16384 对应 ±20 A
    DUST_LOG_DBG("ecat_motor", "%.2f,%.2f,%.2f,%.2f",
                 static_cast<double>(current[0] * 20.0f / 16384.0f), static_cast<double>(current[1] * 20.0f / 16384.0f),
                 static_cast<double>(current[2] * 20.0f / 16384.0f), static_cast<double>(current[3] * 20.0f / 16384.0f));
}

} // namespace instance::chassis

namespace {

/**
 * @brief 初始化底盘电机装配
 * @return true=成功
 */
bool chassis_init()
{
    return instance::chassis::chassis_.Init();
}

} // namespace

CAN_RX_HANDLER(USER_RX_CAN1, instance::chassis::Chassis::kRxIdBase + 0, [](uint8_t* data) { instance::chassis::chassis_.OnRx(0, data); });
CAN_RX_HANDLER(USER_RX_CAN1, instance::chassis::Chassis::kRxIdBase + 1, [](uint8_t* data) { instance::chassis::chassis_.OnRx(1, data); });
CAN_RX_HANDLER(USER_RX_CAN1, instance::chassis::Chassis::kRxIdBase + 2, [](uint8_t* data) { instance::chassis::chassis_.OnRx(2, data); });
CAN_RX_HANDLER(USER_RX_CAN1, instance::chassis::Chassis::kRxIdBase + 3, [](uint8_t* data) { instance::chassis::chassis_.OnRx(3, data); });

REGISTER_INIT(chassis_init, PreInit, High, HaltOnFail, nullptr, "chassis_init");
