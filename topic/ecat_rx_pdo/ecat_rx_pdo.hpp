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

namespace topic::ecat_rx_pdo {

using namespace instance;

#pragma pack(push, 1)

/**
 * @brief 底盘电流命令（偏移 23，8 B）：一帧 C620 控制帧，从站原样转发到 CAN 0x200
 */
struct ChassisCommand
{
    int16_t current[chassis::Chassis::kWheelCount];   // 四轮目标电流原始值，槽 0–3 ↔ CAN 0x201–0x204
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(sizeof(ChassisCommand) == 8);
static_assert(std::is_trivially_copyable_v<ChassisCommand>);

} // namespace topic::ecat_rx_pdo
