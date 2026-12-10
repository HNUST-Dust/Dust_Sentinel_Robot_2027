/**
 * @file ecat_tx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT TxPDO 反馈线格式：遥控 / IMU / 单电机
 * @version 0.1
 * @date 2026-12-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <type_traits>

#include "remote_to.hpp"
#include "imu_to.hpp"

namespace topic::ecat_tx_pdo {

#pragma pack(push, 1)

/**
 * @brief TxPDO 遥控反馈
 */
struct RemoteFeedback
{
    uint32_t source_seq;               // 遥控消息帧序号，每解析一帧自增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs（非 PDO 组帧时刻）
    float    axis[4];                  // 归一化 [-1, 1]：chassisx / chassisy / yaw / pitch
    uint16_t controls;                 // 开关位：bit0 整车总开关、bit1 底盘 Spin、bit2 射击、bit3 装填、bit4 自瞄、bit5 超级电容、bit6~10 自定义
    uint8_t  protocol;                 // 遥控协议；0 = 未报告（本版恒 0）
    uint8_t  status;                   // bit0 = 收到过有效遥控帧；bit1 保留

    void Fill(const ::topic::remote_to::Message& msg);          // 从遥控消息填充
};

/**
 * @brief TxPDO IMU 反馈
 */
struct ImuFeedback
{
    uint32_t source_seq;               // IMU 姿态帧序号，每解算一帧自增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs
    float    yaw;                      // 偏航角 rad
    float    pitch;                    // 俯仰角 rad
    float    quaternion[4];            // 姿态四元数 w, x, y, z
    float    gyro[3];                  // 角速度，rad/s
    float    accel[3];                 // 加速度，m/s²
    uint16_t flags;                    // bit0 = 已产生过姿态；其余保留为 0

    void Fill(const ::topic::imu_to::Message& msg);             // 从 IMU 消息填充
};

/**
 * @brief TxPDO DJI 电机反馈（每槽 9 B）
 */
struct DjiMotorFeedback
{
    bool     status;                   // true = 在线（槽位 = 数组下标）
    float    omega;                    // 轮角速度 rad/s
    float    current;                  // 实际电流 A
};

/**
 * @brief TxPDO 达妙电机反馈（每槽 13 B）
 */
struct GimbalFeedback
{
    uint8_t  status;                   // 0=未上电（无反馈）；1=失能；2=使能；3=错误
    float    position;                 // 输出轴角度 rad
    float    omega;                    // 输出轴角速度 rad/s
    float    torque;                   // 实际力矩 N·m
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(sizeof(RemoteFeedback) == 28);
static_assert(sizeof(ImuFeedback) == 58);
static_assert(sizeof(DjiMotorFeedback) == 9);
static_assert(sizeof(GimbalFeedback) == 13);
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<DjiMotorFeedback>);
static_assert(std::is_trivially_copyable_v<GimbalFeedback>);

} // namespace topic::ecat_tx_pdo
