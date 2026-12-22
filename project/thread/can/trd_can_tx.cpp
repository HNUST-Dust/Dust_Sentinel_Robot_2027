/**
 * @file trd_can_tx.cpp
 * @author qingyu
 * @brief CAN TX 线程——can0 / can1 / can3 三路独立线程阻塞等各自队列并发送
 * @version 0.4
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <zephyr/kernel.h>

extern "C" {
#include "hpm_soc.h"
#include "hpm_mcan_drv.h"
}

#include "thread.hpp"
#include "Init_entry.hpp"
#include "to_can_tx.hpp"
#include "can.hpp"
#include "Irq_handlers.hpp"
#include "log.hpp"

#pragma message "Compiling Thread/Can"

namespace thread::can {

// k_msgq vs zbus：zbus 多个发布者共用一个 channel 会互相覆盖；
// k_msgq 内部拷贝数据，多 put 一 get 天然支持多发布者，且满时丢帧不阻塞。
// 每路 CAN 独立发送线程 + K_NO_WAIT 非阻塞发送，防止单路总线异常拖累其余总线。

static Can user_can0{};
static Can user_can1{};
static Can user_can3{};

struct CanTxChannel
{
	Thread<2048>    thread {};
	Can&            can;
	k_msgq*         msgq;
	const char*     name;
	const device*   dev;
	MCAN_Type*      base;
	Can::RxCallback rx_cb;
	uint32_t        last_tx_err_ms = 0;
};

static CanTxChannel channels_[] {
	{ {}, user_can0, &user_can0_msgq, "can0", DEVICE_DT_GET(DT_ALIAS(user_can0)), HPM_MCAN0, user_can0_rx_callback },
	{ {}, user_can1, &user_can1_msgq, "can1", DEVICE_DT_GET(DT_ALIAS(user_can1)), HPM_MCAN1, user_can1_rx_callback },
	{ {}, user_can3, &user_can3_msgq, "can3", DEVICE_DT_GET(DT_ALIAS(user_can3)), HPM_MCAN3, user_can3_rx_callback },
};

static constexpr std::size_t kCanCount = sizeof(channels_) / sizeof(channels_[0]);

/**
 * @brief 单路 CAN 发送线程任务：阻塞等待本路队列，非阻塞发送并处理 bus-off 恢复
 * @param context 对应的 CanTxChannel 指针
 * @return Continue=本帧发送结束
 */
static TaskResult Task(void* context)
{
	auto* channel = static_cast<CanTxChannel*>(context);
	topic::to_can_tx::Message msg{};

	if (k_msgq_get(channel->msgq, &msg, K_FOREVER) != 0) {
		return TaskResult::Continue;
	}

	bool tx_ok = false;

	if ((channel->base->CCCR & MCAN_CCCR_INIT_MASK) == 0U) 
	{
		constexpr uint32_t kTxBufMask = (1U << 4) - 1U;				// mcan_hpmicro 默认仅配 4 个专用 TX buffer (0..3)
		uint32_t free_mask = (~channel->base->TXBRP) & kTxBufMask;

		if (free_mask == 0U && channel != &channels_[2]) {
			const uint32_t wait_start = k_cycle_get_32();
			const uint32_t wait_limit = k_us_to_cyc_ceil32(150U);
			while (free_mask == 0U && (k_cycle_get_32() - wait_start) < wait_limit) {
				free_mask = (~channel->base->TXBRP) & kTxBufMask;
			}
		}

		if (free_mask == 0U) {
			k_usleep(500);
			free_mask = (~channel->base->TXBRP) & kTxBufMask;
		}

		if (free_mask != 0U) {
			const uint32_t slot = static_cast<uint32_t>(__builtin_ctz(free_mask));
			mcan_tx_frame_t mcan_tx {};
			mcan_tx.std_id = msg.tx_id;
			mcan_tx.dlc    = 8U;
			std::memcpy(mcan_tx.data_8, msg.data, 8);
			tx_ok = (mcan_transmit_via_txbuf_nonblocking(channel->base, slot, &mcan_tx) == status_success);
		}
	}

	if (!tx_ok)
	{
		constexpr uint32_t kTxErrLogIntervalMs = 10000;
		const     uint32_t now_ms = k_uptime_get_32();

		if ((now_ms - channel->last_tx_err_ms) >= kTxErrLogIntervalMs) {
			channel->last_tx_err_ms = now_ms;
			DUST_LOG_ERR("%s tx fail id=0x%x", channel->name, static_cast<unsigned>(msg.tx_id));
		}
		channel->can.Recover();                         // bus-off 则 stop+start 恢复
	}

	return TaskResult::Continue;
}

/**
 * @brief 初始化 user_can0 / user_can1 / user_can3 并挂接收分发回调
 * @return true=成功
 */
bool thread_init()
{
	const can_filter filter { .id = 0, .mask = 0, .flags = 0 };

	for (std::size_t i = 0; i < kCanCount; ++i)
	{
		if (!device_is_ready(channels_[i].dev)) {
			DUST_LOG_ERR("user_%s not ready", channels_[i].name);
			return false;
		}

		channels_[i].can.Init(channels_[i].dev, filter);
		channels_[i].can.SetRxCallback(channels_[i].rx_cb);

		DUST_LOG_INF("user_%s ready", channels_[i].name);
	}

	return true;
}

/**
 * @brief 启动三路独立 CAN TX 线程
 * @return true=成功
 */
bool thread_start()
{
	for (std::size_t i = 0; i < kCanCount; ++i) {
		channels_[i].thread.Start(Task, K_NO_WAIT, ThreadPrio::High, &channels_[i], channels_[i].name);
	}
	return true;
}

REGISTER_INIT(thread_init, PreInit, High, HaltOnFail, nullptr, "can_init");
REGISTER_THREAD(thread_start, PreThread, ContinueOnFail, "can_start");

} // namespace thread::can
