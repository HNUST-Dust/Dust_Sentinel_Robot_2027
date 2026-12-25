/**
 * @file ecat_rx_pdo.hpp
 * @author qingyu
 * @brief EtherCAT RxPDO 命令线格式：底盘电流命令
 * @version 0.1
 * @date 2026-12-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <type_traits>

#include "chassis.hpp"
#include "friction.hpp"
#include "feeder.hpp"

namespace topic::ecat_rx_pdo {

using namespace instance;

#pragma pack(push, 4)

/**
 * @brief 底盘电流命令（偏移 12，8 B）：一帧 C620 控制帧，从站原样转发到 CAN 0x200
 */
struct ChassisCommand
{
    int16_t current[chassis::Chassis::kCount];   // 四轮目标电流原始值，槽 0–3 ↔ CAN 0x201–0x204
};

/**
 * @brief 摩擦轮电流命令（偏移 20，4 B）：两颗 DJI 控制帧，从站原样转发到 CAN3 0x200
 */
struct FrictionCommand
{
    int16_t current[friction::Friction::kCount]; // 两颗摩擦轮目标电流原始值，槽 0–1 ↔ CAN3 0x201–0x202
};

/**
 * @brief 拨弹盘电流命令（偏移 24，4 B）：一颗 C610 控制帧，从站转发到 CAN0 0x200 槽 3 (0x204)
 */
struct FeederCommand
{
    int16_t  current;                            // 拨弹盘目标电流原始值
    uint16_t reserved;                           // 4 字节对齐填充
};

/**
 * @brief 每槽命令状态（与上位机 topic/gimbal 的 Cmd 枚举对齐）
 */
enum class GimbalCmd : uint8_t
{
    Normal   = 1,                       		// 正常透传该槽力矩
    Enable   = 2,                       		// 使能该槽电机
    Disable  = 3,                       		// 失能该槽电机
    SaveZero = 4,                       		// 保存该槽电机当前位置为零点
};

/**
 * @brief 云台下行报文（偏移 28，20 B）：四槽目标力矩（N·m）+ 每槽命令状态
 */
struct GimbalCommand
{
    float     torque[4];               			// 四槽目标力矩 N·m，槽位 = 数组下标
    GimbalCmd cmd[4];                  			// 每槽命令状态：0=无命令 1=正常（透传力矩）2=使能 3=失能 4=设零

    /**
     * @brief 用四槽目标力矩填满
     * @param torque_nm 四槽目标力矩 N·m（下标 = 槽位）
     */
    void Fill(const float (&torque_nm)[4])
    {
        for (uint8_t i = 0; i < 4; ++i) {
            torque[i] = torque_nm[i];
        }
    }
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(sizeof(GimbalCmd) == 1);
static_assert(sizeof(ChassisCommand) == 8);
static_assert(sizeof(FrictionCommand) == 4);
static_assert(sizeof(FeederCommand) == 4);
static_assert(sizeof(GimbalCommand) == 20);
static_assert(std::is_trivially_copyable_v<ChassisCommand>);
static_assert(std::is_trivially_copyable_v<FrictionCommand>);
static_assert(std::is_trivially_copyable_v<FeederCommand>);
static_assert(std::is_trivially_copyable_v<GimbalCommand>);

} // namespace topic::ecat_rx_pdo
