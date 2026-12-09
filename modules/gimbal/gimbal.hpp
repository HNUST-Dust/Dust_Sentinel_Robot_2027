/**
 * @file gimbal.hpp
 * @author qingyu
 * @brief 达妙电机装配：4 颗 DM 电机的接收、反馈快照与力矩下发
 * @version 0.1
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <zephyr/kernel.h>

#include "dm.hpp"
#include "ecat_rx_pdo.hpp"

namespace instance::gimbal {

/**
 * @brief 达妙电机状态（反馈块 status 字段）
 */
enum class DmState : uint8_t
{
    Unpowered = 0,                  // 未上电：无反馈（超时）
    Disabled  = 1,                  // 已反馈，但处于失能态
    Enabled   = 2,                  // 已使能
    Error     = 3,                  // 错误（具体错误码见驱动）
};

/**
 * @brief 4 颗达妙电机装配（大/小 yaw、上/下 pitch）
 *
 * 只做 CAN 收发与状态维护，控制律在上位机。
 */
class Gimbal final
{
public:
    static constexpr uint8_t kCount = 4;

    /**
     * @brief 单槽配置
     */
    struct SlotConfig
    {
        k_msgq*  tx_queue  = nullptr;   // 控制帧发送队列
        uint16_t can_id    = 0;         // 控制帧 ID
        float    tmax      = 10.0f;     // 本地力矩上限 N·m
    };

#pragma pack(push, 1)
    /**
     * @brief 单槽反馈快照（与 TxPDO 的 GimbalFeedback 同布局）
     */
    struct Feedback
    {
        DmState  status;                // 未上电 / 失能 / 使能 / 错误
        float    position;              // 输出轴角度 rad
        float    omega;                 // 输出轴角速度 rad/s
        float    torque;                // 实际力矩 N·m
    };
#pragma pack(pop)

    bool Init(const SlotConfig (&cfg)[kCount]);              // 逐槽初始化
    const Feedback (&ReadAll())[kCount];                     // 维护整组快照并返回
    uint16_t AgeMs(uint8_t slot) const;                      // 距该槽最近一次反馈的 ms
    void OnRx(uint8_t slot, uint8_t* data);                  // CAN 接收（ISR 上下文）
    void Publish(const ::topic::ecat_rx_pdo::GimbalCommand& cmd);  // 按每槽 cmd 处理：None 不发 / Normal 力矩 / Enable·Disable 命令
    void SendCmd(uint8_t slot, DmMotor::Cmd cmd);            // 按槽发送使能/失能等命令帧

private:
    void PublishTorque(uint8_t slot, float torque);          // 单槽力矩帧（限幅 + MIT）
    DmMotor    motor_[kCount] {};
    SlotConfig cfg_[kCount] {};
    Feedback   fb_[kCount] {};
    uint32_t   last_rx_us_[kCount] {};
    uint32_t   tx_version_ = 0;
    bool       ready_ = false;
};

inline Gimbal gimbal_;                                 		// 模块唯一实例

} // namespace instance::gimbal
