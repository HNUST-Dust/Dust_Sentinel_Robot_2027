/**
 * @file boot_confirm.hpp
 * @author qingyu
 * @brief APP 试运行看门狗喂狗与持久化状态确认
 * @version 0.1
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#pragma once

#include <cstdint>

#include "boot_state.hpp"

namespace instance::boot_confirm {

/**
 * @brief 试运行确认器：读取 Bootloader 持久状态，Trial 态喂狗并在自检通过后确认
 */
class BootConfirm final
{
public:
    bool Init();                                                                // 加载双页状态并在 Trial 态立即喂狗
    void FeedWatchdog();                                                        // 试运行期间喂硬件看门狗
    bool ConfirmApp();                                                          // 确认新版 APP 可用（写入 Confirmed）

    topic::boot_state::BootState   State() const { return record_.state; }          // 当前持久状态
    topic::boot_state::FlashSource Source() const { return record_.flash_source; }  // 当前固件来源
    uint64_t OtaTimestamp() const { return record_.ota_timestamp; }                 // 最近一次 OTA 时间戳
    bool IsTrial() const { return record_.state == topic::boot_state::BootState::Trial; }

private:
    static bool     ReadPage(uint8_t area_id, topic::boot_state::PersistentRecord& out);
    static bool     WritePage(uint8_t area_id, const topic::boot_state::PersistentRecord& record);
    static uint32_t CalcCrc(const topic::boot_state::PersistentRecord& record);

    topic::boot_state::PersistentRecord record_      {};
    uint8_t                             active_page_ = 0;
    bool                                wdt_active_  = false;
};

} // namespace instance::boot_confirm
