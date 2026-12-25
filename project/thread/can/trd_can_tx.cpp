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
#include "trd_can_tx.hpp"
#include "Init_entry.hpp"
#include "to_can_tx.hpp"
#include "can.hpp"
#include "Irq_handlers.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"

#pragma message "Compiling Thread/Can"

namespace thread::can {

// k_msgq vs zbus：zbus 多个发布者共用一个 channel 会互相覆盖；
// k_msgq 内部拷贝数据，多 put 一 get 天然支持多发布者，且满时丢帧不阻塞。
// 每路 CAN 独立发送线程 + K_NO_WAIT 非阻塞发送，防止单路总线异常拖累其余总线。

static Can user_can0{};
static Can user_can1{};
// static Can user_can2{};	// 硬件异常暂时停用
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
	k_mutex         tx_mutex {};
	uint32_t        last_tx_err_ms = 0;
	uint32_t        direct_ok_cnt  = 0;	// 快路径直写硬件槽成功次数
	uint32_t        fallback_cnt   = 0;	// 回退至后台队列次数
	uint32_t        drop_cnt       = 0;	// 兜底队列满丢帧次数
};

#if defined(CONFIG_CAN_FD_MODE)
static constexpr uint32_t kTxBufMask = (1U << 4) - 1U;	// CAN-FD 模式：4 个专用 TX buffer (0..3)
#else
static constexpr uint32_t kTxBufMask = (1U << 16) - 1U;	// 经典 CAN 模式：16 个专用 TX buffer (0..15)
#endif

static CanTxChannel channels_[] {
	{ {}, user_can0, &user_can0_msgq, "can0", DEVICE_DT_GET(DT_ALIAS(user_can0)), HPM_MCAN0, user_can0_rx_callback },
	{ {}, user_can1, &user_can1_msgq, "can1", DEVICE_DT_GET(DT_ALIAS(user_can1)), HPM_MCAN1, user_can1_rx_callback },
	// { {}, user_can2, &user_can2_msgq, "can2", DEVICE_DT_GET(DT_ALIAS(user_can2)), HPM_MCAN2, user_can2_rx_callback }, // 硬件异常暂时停用
	{ {}, user_can3, &user_can3_msgq, "can3", DEVICE_DT_GET(DT_ALIAS(user_can3)), HPM_MCAN3, user_can3_rx_callback },
};

/**
 * @brief 按发送队列指针查找对应的 CAN 通道实例
 * @param msgq 队列指针（&user_can0_msgq / &user_can1_msgq / &user_can3_msgq）
 * @return 匹配的通道指针，未找到返回 nullptr
 */
__attribute__((section(".isr")))
static CanTxChannel* FindChannel(k_msgq* msgq)
{
	for (auto& ch : channels_) {
		if (ch.msgq == msgq) {
			return &ch;
		}
	}
	return nullptr;
}

/**
 * @brief 检查 TXBRP 空闲槽并直接写入一帧标准数据帧到 MCAN 硬件 TX buffer
 * @note 调用方必须持有 ch->tx_mutex，避免调用线程与后台兜底线程争用同一槽位
 * @param ch    目标通道
 * @param tx_id 标准帧 CAN ID
 * @param data  8 字节负载
 * @return true=写入并触发发送成功，false=4 个硬件槽全满或硬件拒绝
 */
__attribute__((section(".isr")))
static bool TryWriteTxBuf(CanTxChannel* ch, uint16_t tx_id, const uint8_t data[8])
{
	const uint32_t free_mask = (~ch->base->TXBRP) & kTxBufMask;
	if (free_mask == 0U) {
		return false;
	}

	const uint32_t slot = static_cast<uint32_t>(__builtin_ctz(free_mask));
	
	mcan_tx_frame_t mcan_tx {};
	mcan_tx.std_id = tx_id;
	mcan_tx.dlc    = 8U;
	std::memcpy(mcan_tx.data_8, data, 8);

	return mcan_transmit_via_txbuf_nonblocking(ch->base, slot, &mcan_tx) == status_success;
}

/**
 * @brief 快路径发送：优先直写硬件 TX buffer；满槽时周期帧直接丢弃，命令帧入队交由后台线程兜底
 * @param msgq        目标通道队列
 * @param tx_id       标准帧 CAN ID
 * @param data        8 字节负载
 * @param version     可选序号（仅兜底入队时携带）
 * @param latest_only true=周期性控制帧（只吃最新帧，满槽不排队），false=命令帧（满槽入队兜底）
 * @return true=已直写或已成功入队，false=未发出（丢弃或兜底队列已满）
 */
__attribute__((section(".isr")))
bool SendFast(k_msgq* msgq, uint16_t tx_id, const uint8_t data[8], uint32_t version, bool latest_only)
{
	CanTxChannel* ch = FindChannel(msgq);
	if (ch != nullptr && (latest_only || k_msgq_num_used_get(ch->msgq) == 0U) && (ch->base->CCCR & MCAN_CCCR_INIT_MASK) == 0U)
	{
		if (k_mutex_lock(&ch->tx_mutex, K_NO_WAIT) == 0) 
		{
			const bool direct_ok = (latest_only || k_msgq_num_used_get(ch->msgq) == 0U) && TryWriteTxBuf(ch, tx_id, data);
			k_mutex_unlock(&ch->tx_mutex);
			if (direct_ok) {
				++ch->direct_ok_cnt;
				return true;
			}
		}
	}

	if (latest_only) {
		if (ch != nullptr) {
			++ch->drop_cnt;
			if (ch == &channels_[2]) {
				constexpr uint32_t kTxErrLogIntervalMs = 10000;
				const uint32_t now_ms = k_uptime_get_32();
				if ((now_ms - ch->last_tx_err_ms) >= kTxErrLogIntervalMs) {
					ch->last_tx_err_ms = now_ms;
					DUST_LOG_ERR("%s tx drop id=0x%x ok=%u drop=%u cccr=0x%x psr=0x%x txbrp=0x%x",
						ch->name, static_cast<unsigned>(tx_id),
						static_cast<unsigned>(ch->direct_ok_cnt),
						static_cast<unsigned>(ch->drop_cnt),
						static_cast<unsigned>(ch->base->CCCR),
						static_cast<unsigned>(ch->base->PSR),
						static_cast<unsigned>(ch->base->TXBRP));
				}
			}
		}
		return false;
	}

	topic::to_can_tx::Message msg {};
	msg.tx_id   = tx_id;
	msg.version = version;
	std::memcpy(msg.data, data, 8);
	const bool queued = (k_msgq_put(msgq, &msg, K_NO_WAIT) == 0);

	if (ch != nullptr) {
		if (queued) {
			++ch->fallback_cnt;
		} else {
			++ch->drop_cnt;
		}
	}
	
	return queued;
}

/**
 * @brief 读取指定通道（0=can0, 1=can1, 2=can3）的快路径发送统计
 * @param idx 通道下标
 * @param out 输出统计快照
 * @return true=下标有效并已填充
 */
bool GetTxStats(uint8_t idx, TxStats& out)
{
	if (idx >= sizeof(channels_) / sizeof(channels_[0])) {
		return false;
	}
	out.direct_ok = channels_[idx].direct_ok_cnt;
	out.fallback  = channels_[idx].fallback_cnt;
	out.drop      = channels_[idx].drop_cnt;
	return true;
}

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
		k_mutex_lock(&channel->tx_mutex, K_FOREVER);
		tx_ok = TryWriteTxBuf(channel, msg.tx_id, msg.data);
		k_mutex_unlock(&channel->tx_mutex);

		if (!tx_ok && channel != &channels_[2]) 
		{
			k_usleep(100);
			k_mutex_lock(&channel->tx_mutex, K_FOREVER);
			tx_ok = TryWriteTxBuf(channel, msg.tx_id, msg.data);
			k_mutex_unlock(&channel->tx_mutex);
		}

		if (!tx_ok) 
		{
			k_usleep(500);
			k_mutex_lock(&channel->tx_mutex, K_FOREVER);
			tx_ok = TryWriteTxBuf(channel, msg.tx_id, msg.data);
			k_mutex_unlock(&channel->tx_mutex);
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

		k_mutex_init(&channels_[i].tx_mutex);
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

static void CmdCan(uint8_t* args)
{
	(void)args;
	for (std::size_t i = 0; i < kCanCount; ++i) {
		const auto& ch = channels_[i];
		const uint32_t ecr = ch.base->ECR;
		const uint32_t psr = ch.base->PSR;
		DUST_LOG_RAW("%s: ok=%u fb=%u drop=%u cccr=0x%x psr=0x%x(lec=%u bo=%u ep=%u ew=%u) tec=%u rec=%u txbrp=0x%x",
			ch.name,
			static_cast<unsigned>(ch.direct_ok_cnt),
			static_cast<unsigned>(ch.fallback_cnt),
			static_cast<unsigned>(ch.drop_cnt),
			static_cast<unsigned>(ch.base->CCCR),
			static_cast<unsigned>(psr),
			static_cast<unsigned>(psr & 0x7U),
			static_cast<unsigned>((psr >> 7) & 1U),
			static_cast<unsigned>((psr >> 5) & 1U),
			static_cast<unsigned>((psr >> 6) & 1U),
			static_cast<unsigned>(ecr & 0xFFU),
			static_cast<unsigned>((ecr >> 8) & 0x7FU),
			static_cast<unsigned>(ch.base->TXBRP));
	}
}

REGISTER_SHELL_CMD("can", "show CAN tx stats and MCAN registers", CmdCan);

REGISTER_INIT(thread_init, PreInit, High, HaltOnFail, nullptr, "can_init");
REGISTER_THREAD(thread_start, PreThread, ContinueOnFail, "can_start");

} // namespace thread::can
