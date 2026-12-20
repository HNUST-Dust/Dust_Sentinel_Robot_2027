/**
 * @file boot_confirm.cpp
 * @author qingyu
 * @brief APP 试运行看门狗喂狗与持久化状态确认实现
 * @version 0.1
 * @date 2026-12-18
 *
 * @copyright Copyright (c) 2026
 */

#include "boot_confirm.hpp"

#include <cstddef>
#include <zephyr/storage/flash_map.h>
#include <zephyr/sys/crc.h>

extern "C" {

#include "hpm_clock_drv.h"
#include "hpm_ewdg_drv.h"

}

namespace instance::boot_confirm {

namespace {

constexpr uint8_t  kStateAreaA = FIXED_PARTITION_ID(boot_state_a_partition);
constexpr uint8_t  kStateAreaB = FIXED_PARTITION_ID(boot_state_b_partition);
constexpr uint32_t kSectorSize = 4096;

} // namespace

/**
 * @brief 计算持久化记录除 record_crc32 外的 IEEE CRC32
 */
uint32_t BootConfirm::CalcCrc(const topic::boot_state::PersistentRecord& record)
{
    return crc32_ieee(reinterpret_cast<const uint8_t*>(&record), offsetof(topic::boot_state::PersistentRecord, record_crc32));
}

/**
 * @brief 读取并校验单页状态记录
 */
bool BootConfirm::ReadPage(uint8_t area_id, topic::boot_state::PersistentRecord& out)
{
    const struct flash_area* fa = nullptr;
    if (flash_area_open(area_id, &fa) != 0) {
        return false;
    }

    const int rc = flash_area_read(fa, 0, &out, sizeof(out));
    flash_area_close(fa);
    if (rc != 0 || out.magic != topic::boot_state::kStateMagic) {
        return false;
    }

    return out.record_crc32 == CalcCrc(out);
}

/**
 * @brief 擦除并写入单页状态记录
 */
bool BootConfirm::WritePage(uint8_t area_id, const topic::boot_state::PersistentRecord& record)
{
    const struct flash_area* fa = nullptr;
    if (flash_area_open(area_id, &fa) != 0) {
        return false;
    }

    int rc = flash_area_erase(fa, 0, kSectorSize);
    if (rc == 0) {
        rc = flash_area_write(fa, 0, &record, sizeof(record));
    }

    flash_area_close(fa);
    return rc == 0;
}

/**
 * @brief 加载持久化状态；若处于 Trial 态则立即喂一次硬件看门狗
 * @return true=初始化完成
 */
bool BootConfirm::Init()
{
    topic::boot_state::PersistentRecord rec_a {};
    topic::boot_state::PersistentRecord rec_b {};

    const bool valid_a = ReadPage(kStateAreaA, rec_a);
    const bool valid_b = ReadPage(kStateAreaB, rec_b);

	if (valid_a && valid_b) 
	{
        if (rec_b.seq >= rec_a.seq) {
            record_      = rec_b;
            active_page_ = 1;
        } else {
            record_      = rec_a;
            active_page_ = 0;
        }
    } 
	else if (valid_a) 
	{
        record_      = rec_a;
        active_page_ = 0;
    }
	else if (valid_b) 
	{
        record_      = rec_b;
        active_page_ = 1;
    }
	else 
	{
        record_       = {};
        record_.magic = topic::boot_state::kStateMagic;
        record_.state = topic::boot_state::BootState::Idle;
        active_page_  = 0;
    }

    if (record_.state == topic::boot_state::BootState::Trial ||
        record_.flash_source == topic::boot_state::FlashSource::Manual)
	{
        clock_add_to_group(clock_watchdog0, 0);
        wdt_active_ = true;
        FeedWatchdog();
    }

    return true;
}

/**
 * @brief 若看门狗处于激活状态则执行喂狗
 */
void BootConfirm::FeedWatchdog()
{
    if (wdt_active_) {
        (void)ewdg_refresh(HPM_EWDG0);
    }
}

/**
 * @brief APP 自检通过后写入 Confirmed 状态并保存
 * @return true=写入成功
 */
bool BootConfirm::ConfirmApp()
{
    if (record_.state != topic::boot_state::BootState::Trial) {
        return true;
    }

    const uint8_t next_page = (active_page_ == 0U) ? 1U : 0U;
    const uint8_t target_id = (next_page == 0U) ? kStateAreaA : kStateAreaB;

    record_.state        = topic::boot_state::BootState::Confirmed;
    record_.app_valid    = 1;
    record_.seq         += 1U;
    record_.record_crc32 = CalcCrc(record_);

    if (!WritePage(target_id, record_)) {
        return false;
    }

    active_page_ = next_page;
    return true;
}

} // namespace instance::boot_confirm
