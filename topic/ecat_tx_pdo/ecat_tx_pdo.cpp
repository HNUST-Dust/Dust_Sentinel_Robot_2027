/**
 * @file ecat_tx_pdo.cpp
 * @author qingyu
 * @brief EtherCAT TxPDO 反馈线格式的填数据实现
 * @version 0.1
 * @date 2026-12-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstring>

#include "ecat_tx_pdo.hpp"

namespace topic::ecat_tx_pdo {

/**
 * @brief 用遥控消息填充 TxPDO 遥控反馈
 * @param msg 最近一帧遥控消息
 */
void RemoteFeedback::Fill(const ::topic::remote_to::Message& msg)
{
    using StartMode = ::topic::remote_to::StartMode;

    source_seq     = msg.version;
    sample_tick_us = msg.sample_us;

    axis[0] = msg.chassisx;
    axis[1] = msg.chassisy;
    axis[2] = msg.yaw;
    axis[3] = msg.pitch;

    const bool on[] {
        msg.robot_ctrl    == StartMode::On,
        msg.chassis_mode  == ::topic::remote_to::ChassisMode::Spin,
        msg.shoot_ctrl    == StartMode::On,
        msg.reload_ctrl   == StartMode::On,
        msg.autoaim_ctrl  == StartMode::On,
        msg.supercap_ctrl == StartMode::On,
        msg.custom1       == StartMode::On,
        msg.custom2       == StartMode::On,
        msg.custom3       == StartMode::On,
        msg.custom4       == StartMode::On,
        msg.custom5      == StartMode::On,
    };

    controls = 0;

    for (uint8_t i = 0; i < sizeof(on) / sizeof(on[0]); ++i)
    {
        controls |= static_cast<uint16_t>(on[i]) << i;
    }

    status = (msg.version != 0) ? 1u : 0u;
}

/**
 * @brief 用 IMU 消息填充 TxPDO IMU 反馈
 * @param msg 最近一帧 IMU 消息
 */
void ImuFeedback::Fill(const ::topic::imu_to::Message& msg)
{
    source_seq     = msg.version;
    sample_tick_us = msg.sample_us;

    std::memcpy(quaternion, msg.quaternion, sizeof(quaternion));
    std::memcpy(gyro,       msg.gyro,       sizeof(gyro));
    std::memcpy(accel,      msg.accel,      sizeof(accel));

    flags = (msg.version != 0) ? 1u : 0u;
}

/**
 * @brief 填充单个槽位的 DJI 电机反馈
 * @param slot    槽位号 0..3
 * @param status  状态位
 * @param omega   轮角速度 rad/s
 * @param current 实际电流 A
 */
void DjiMotorFeedback::Fill(uint16_t slot, uint16_t status, float omega, float current)
{
    this->id      = slot;
    this->status  = status;
    this->omega   = omega;
    this->current = current;
}

} // namespace topic::ecat_tx_pdo
