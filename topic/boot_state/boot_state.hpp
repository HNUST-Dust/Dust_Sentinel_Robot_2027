/**
 * @file boot_state.hpp
 * @author qingyu
 * @brief Bootloader 与 APP 共用的持久化状态与节点模式定义
 * @version 0.3
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>
#include <type_traits>

namespace topic::boot_state {

static constexpr uint32_t kStateMagic = 0x54534244;   // "DBST"

/**
 * @brief 节点当前运行模式（TxPDO 公共头偏移 +8，供上位机区分 Bootloader 与 APP）
 */
enum class NodeMode : uint8_t
{
    Bootloader = 1,
    App        = 2,
};

/**
 * @brief 持久化烧录与试运行状态（TxPDO 公共头偏移 +9）
 */
enum class BootState : uint8_t
{
    Idle        = 0,
    Receiving   = 1,
    RxVerified  = 2,
    FlashingApp = 3,
    Trial       = 4,
    Reverting   = 5,
    RolledBack  = 6,
    Confirmed   = 7,
};

#pragma pack(push, 1)

/**
 * @brief 存入状态区 A/B 的持久化记录（双页 Ping-Pong）
 */
struct PersistentRecord
{
    uint32_t  magic;         // 固定 kStateMagic
    uint32_t  seq;           // 递增序号，取 crc32 合法且 seq 最大的一页
    BootState state;         // 当前持久状态
    uint8_t   app_valid;     // 正常区镜像校验标记（1=有效）
    uint16_t  reserved;
    uint32_t  target_size;   // 待更新目标固件字节数
    uint32_t  target_crc32;  // 待更新目标固件整包 CRC32
    uint32_t  rx_bytes;      // 已写入接收区的字节数
    uint32_t  app_size;      // 当前正常区固件字节数
    uint32_t  app_crc32;     // 当前正常区固件 CRC32
    uint32_t  old_size;      // 交换保留在接收区的旧版固件字节数
    uint32_t  old_crc32;     // 交换保留在接收区的旧版固件 CRC32
    uint32_t  swap_offset;   // scratch 交换已完成偏移
    uint32_t  record_crc32;  // 本记录除 record_crc32 外所有字段的 CRC32
};

#pragma pack(pop)

static_assert(std::is_trivially_copyable_v<PersistentRecord>);

} // namespace topic::boot_state
