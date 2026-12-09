/**
 * @file gimbal.cpp
 * @author qingyu
 * @brief 达妙电机装配实现：CAN 接收、反馈快照、力矩下发
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <zephyr/kernel.h>

#include "gimbal.hpp"
#include "Irq_handlers.h"
#include "Init_entry.hpp"
#include "log.hpp"
#include "to_can_tx.hpp"

namespace instance::gimbal {

namespace {

constexpr uint32_t kOnlineAgeMs = 100;      // 在线判定阈值 ms

constexpr float kPmax = 12.5f;
constexpr float kVmax = 30.0f;

/**
 * @brief 当前 MCU 本地时刻（µs，32 位）
 * @return µs 计数
 */
uint32_t NowUs()
{
    return static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));
}

} // namespace

/**
 * @brief 逐槽初始化达妙电机
 * @param cfg 各槽配置（总线队列、控制/反馈 ID、本地力矩上限）
 * @return true=成功
 */
bool Gimbal::Init(const SlotConfig (&cfg)[kCount])
{
    for (uint8_t i = 0; i < kCount; ++i)
    {
        if (cfg[i].tx_queue == nullptr) {
            return false;
        }

        cfg_[i] = cfg[i];

        DmMotor::Config m {
            .ctrl_met      = ControlMethon::Mit,
            .can_id        = cfg[i].can_id,
            .master_id     = 0,                 // 驱动不用；反馈靠 CAN_RX_HANDLER 的 ID 分发
            .gearbox_ratio = 10.0f,
            .wheel_r       = 0.0f,
            .kp            = 0.0f,
            .kd            = 0.0f,
            .PMAX          = kPmax,
            .VMAX          = kVmax,
            .TMAX          = cfg[i].tmax,
        };

        motor_[i].Init(m);
    }

    ready_ = true;
    return true;
}

/**
 * @brief 距该槽最近一次反馈的时间
 * @param slot 槽位 0–3
 * @return ms，饱和 0xFFFF（从未收到）
 */
uint16_t Gimbal::AgeMs(uint8_t slot) const
{
    if (slot >= kCount || last_rx_us_[slot] == 0) {
        return UINT16_MAX;
    }

    const uint32_t age = (NowUs() - last_rx_us_[slot]) / 1000u;

    return static_cast<uint16_t>(age > UINT16_MAX ? UINT16_MAX : age);
}

/**
 * @brief 维护并按 PDO 布局返回整组反馈快照
 * @return 四槽快照数组的引用
 */
const Gimbal::Feedback (&Gimbal::ReadAll())[Gimbal::kCount]
{
    for (uint8_t i = 0; i < kCount; ++i)
    {
        const auto snap = motor_[i].ReadAll();

        DmState state = DmState::Unpowered;

        if (AgeMs(i) < kOnlineAgeMs) 
		{
            if (snap.err == DmErrorStatus::Enable) {
                state = DmState::Enabled;
            } else if (snap.err == DmErrorStatus::Disable) {
                state = DmState::Disabled;
            } else {
                state = DmState::Error;
            }
        }

        fb_[i].status   = state;
        fb_[i].position = snap.radian;
        fb_[i].omega    = snap.omega;
        fb_[i].torque   = snap.torque;
    }

    return fb_;
}

/**
 * @brief CAN 接收分发：解析反馈并记录接收时刻
 * @param slot 槽位 0–3
 * @param data 8 字节反馈数据
 */
void Gimbal::OnRx(uint8_t slot, uint8_t* data)
{
    if (!ready_ || slot >= kCount) {
        return;
    }

    motor_[slot].CanCpltRxCallback(data);
    last_rx_us_[slot] = NowUs();
}

/**
 * @brief 单槽力矩帧（MIT，kp=kd=0），限幅到本地 TMAX
 * @param slot   槽位 0–3
 * @param torque 目标力矩 N·m
 */
void Gimbal::PublishTorque(uint8_t slot, float torque)
{
    float t = torque;

    if (!std::isfinite(t)) {
        t = 0.0f;
    }

    t = std::clamp(t, -cfg_[slot].tmax, cfg_[slot].tmax);

    uint8_t frame[8] {};

    motor_[slot].SetTargetTorque(t);
    motor_[slot].PackCtrlFrame(frame);

    topic::to_can_tx::Message msg {};

    msg.tx_id   = cfg_[slot].can_id;
    msg.version = ++tx_version_;

    std::memcpy(msg.data, frame, sizeof(msg.data));

    k_msgq_put(cfg_[slot].tx_queue, &msg, K_NO_WAIT);
}

/**
 * @brief 按每槽命令状态下发：None 不发 / Normal 力矩 / Enable·Disable 命令帧
 * @param cmd 四槽目标力矩 + 每槽命令状态
 */
void Gimbal::Publish(const ::topic::ecat_rx_pdo::GimbalCommand& cmd)
{
    if (!ready_) {
        return;
    }

    DUST_LOG_DBG("gimbal_cmd", "%d,%d,%d,%d",
                 static_cast<int>(cmd.cmd[0]), static_cast<int>(cmd.cmd[1]),
                 static_cast<int>(cmd.cmd[2]), static_cast<int>(cmd.cmd[3]));

    for (uint8_t i = 0; i < kCount; ++i)
    {
        switch (cmd.cmd[i])
        {
            case ::topic::ecat_rx_pdo::GimbalCmd::None:
				PublishTorque(i, {});
                break;                                          // 无命令：不发送
            case ::topic::ecat_rx_pdo::GimbalCmd::Normal:
                PublishTorque(i, cmd.torque[i]);
                break;                                          // 正常：发力矩帧
            case ::topic::ecat_rx_pdo::GimbalCmd::Enable:
                SendCmd(i, DmMotor::Cmd::Enable);
                break;                                          // 使能：发使能命令帧
            case ::topic::ecat_rx_pdo::GimbalCmd::Disable:
                SendCmd(i, DmMotor::Cmd::Disable);
                break;                                          // 失能：发失能命令帧
            default:
                break;                                          // 非法值：按无命令处理
        }
    }
}

/**
 * @brief 按槽发送命令帧（使能/失能/清错/设零）
 * @param slot 槽位 0–3
 * @param cmd  达妙命令
 */
void Gimbal::SendCmd(uint8_t slot, DmMotor::Cmd cmd)
{
    if (!ready_ || slot >= kCount) {
        return;
    }

    uint8_t frame[8] {};

    motor_[slot].PackCmdFrame(frame, cmd);

    topic::to_can_tx::Message msg {};

    msg.tx_id   = cfg_[slot].can_id;
    msg.version = ++tx_version_;

    std::memcpy(msg.data, frame, sizeof(msg.data));

    k_msgq_put(cfg_[slot].tx_queue, &msg, K_NO_WAIT);
}

} // namespace instance::gimbal

namespace {

/**
 * @brief 初始化四颗达妙电机（槽位表固定，按协议顺序）
 * @return true=成功
 */
bool gimbal_init()
{
    const instance::gimbal::Gimbal::SlotConfig cfg[] {
        { &user_can1_msgq, 0x01, 10.0f },     // 槽 0：大 yaw（CAN1）
        { &user_can0_msgq, 0x03, 10.0f },     // 槽 1：小 yaw（CAN0）
        { &user_can0_msgq, 0x04, 10.0f },     // 槽 2：上 pitch（CAN0）
        { &user_can0_msgq, 0x02, 10.0f },     // 槽 3：下 pitch（CAN0）
    };

    return instance::gimbal::gimbal_.Init(cfg);
}

} // namespace

// 反馈帧 ID = 各槽 Master ID；槽位由注册行给出
CAN_RX_HANDLER(USER_RX_CAN1, 0x11, [](uint8_t* d) { instance::gimbal::gimbal_.OnRx(0, d); });
CAN_RX_HANDLER(USER_RX_CAN0, 0x13, [](uint8_t* d) { instance::gimbal::gimbal_.OnRx(1, d); });
CAN_RX_HANDLER(USER_RX_CAN0, 0x14, [](uint8_t* d) { instance::gimbal::gimbal_.OnRx(2, d); });
CAN_RX_HANDLER(USER_RX_CAN0, 0x12, [](uint8_t* d) { instance::gimbal::gimbal_.OnRx(3, d); });

REGISTER_INIT(gimbal_init, PreInit, High, ContinueOnFail, nullptr, "gimbal_init");
