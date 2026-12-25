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

namespace topic::ecat_tx_pdo {

#pragma pack(push, 4)

/**
 * @brief TxPDO 遥控反馈（32 B，4 字节自然对齐）
 */
struct RemoteFeedback
{
    uint32_t source_seq;               // 遥控消息帧序号，每解析一帧自增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs（非 PDO 组帧时刻）
    float    axis[4];                  // 归一化 [-1, 1]：chassisx / chassisy / yaw / pitch
    uint32_t controls;                 // 开关位：bit0~6 通用两态 start1~7、bit7~14 通用三态 switch1~4（每开关 2 bit：0=Up, 1=Mid, 2=Down）、bit15~31 保留
    uint8_t  status;                   // bit0 = 收到过有效遥控帧；bit1~7 保留
    uint8_t  reserved[3];              // 4 字节对齐填充

    void Fill(const ::topic::remote_to::Message& msg);          // 从遥控消息填充
};

/**
 * @brief TxPDO IMU 反馈（每帧 32 B，4 字节自然对齐）
 */
struct ImuFeedback
{
    uint32_t source_seq;               // 采样计数，每读一帧递增
    uint32_t sample_tick_us;           // 该帧采样时刻，MCU 本地 µs
    float    gyro[3];                  // 角速度，rad/s
    float    accel[3];                 // 加速度，m/s²
};

/**
 * @brief TxPDO DJI 电机反馈（每槽 12 B，4 字节自然对齐）
 */
struct DjiMotorFeedback
{
    bool     status;                   // true = 在线（槽位 = 数组下标）
    uint8_t  reserved[3];              // 4 字节对齐填充
    float    omega;                    // 轮角速度 rad/s
    float    current;                  // 实际电流 A
};

/**
 * @brief TxPDO 达妙电机反馈（每槽 16 B，4 字节自然对齐）
 */
struct GimbalFeedback
{
    uint8_t  status;                   // 0=未上电（无反馈）；1=失能；2=使能；3=错误
    uint8_t  reserved[3];              // 4 字节对齐填充
    float    position;                 // 输出轴角度 rad
    float    omega;                    // 输出轴角速度 rad/s
    float    torque;                   // 实际力矩 N·m
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(sizeof(RemoteFeedback) == 32);
static_assert(sizeof(ImuFeedback) == 32);
static_assert(sizeof(DjiMotorFeedback) == 12);
static_assert(sizeof(GimbalFeedback) == 16);
static_assert(std::is_trivially_copyable_v<RemoteFeedback>);
static_assert(std::is_trivially_copyable_v<ImuFeedback>);
static_assert(std::is_trivially_copyable_v<DjiMotorFeedback>);
static_assert(std::is_trivially_copyable_v<GimbalFeedback>);

} // namespace topic::ecat_tx_pdo
