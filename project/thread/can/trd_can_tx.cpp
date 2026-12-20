/**
 * @file trd_can_tx.cpp
 * @author qingyu
 * @brief CAN TX 线程——阻塞等待两路队列并按就绪事件发送
 * @version 0.3
 * @date 2026-11-18
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include <cstring>
#include <cstddef>
#include <zephyr/kernel.h>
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
static Thread<> thread_{};

static Can user_can0{};
static Can user_can1{};
static Can user_can3{};
static k_timer can3_test_timer_{};

static void OnCan3TestTimer(k_timer* timer)
{
	(void)timer;
	static uint32_t seq = 0;
	const topic::to_can_tx::Message msg {
		.tx_id   = 0x200,
		.version = ++seq,
		.data    = {},
	};
	k_msgq_put(&user_can3_msgq, &msg, K_NO_WAIT);
}

struct CanTxChannel
{
	Can&            can;
	k_msgq*         msgq;
	const char*     name;
	const device*   dev;
	Can::RxCallback rx_cb;
	uint32_t        last_tx_err_ms = 0;
};

static CanTxChannel channels_[] {
	{ user_can0, &user_can0_msgq, "can0", DEVICE_DT_GET(DT_ALIAS(user_can0)), user_can0_rx_callback },
	{ user_can1, &user_can1_msgq, "can1", DEVICE_DT_GET(DT_ALIAS(user_can1)), user_can1_rx_callback },
	{ user_can3, &user_can3_msgq, "can3", DEVICE_DT_GET(DT_ALIAS(user_can3)), user_can3_rx_callback },
};

static constexpr std::size_t kCanCount = sizeof(channels_) / sizeof(channels_[0]);
static k_poll_event events_[kCanCount] {};

/**
 * @brief 处理已就绪通道中的待发送消息
 * @param channel 对应的 CAN 实例、发送队列和日志名称
 */
static void SendPending(CanTxChannel& channel)
{
	topic::to_can_tx::Message msg{};

	while (k_msgq_get(channel.msgq, &msg, K_NO_WAIT) == 0)
	{
		can_frame tx {
			.id = msg.tx_id,
			.dlc = 8,
		};

		std::memcpy(tx.data, msg.data, 8);

		if (!channel.can.Send(&tx, K_MSEC(1))) 
		{
			constexpr uint32_t kTxErrLogIntervalMs = 10000;
			const     uint32_t now_ms = k_uptime_get_32();
			
			if ((now_ms - channel.last_tx_err_ms) >= kTxErrLogIntervalMs) {
				channel.last_tx_err_ms = now_ms;
				DUST_LOG_ERR("%s tx fail id=0x%x", channel.name, static_cast<unsigned>(tx.id));
			}
			channel.can.Recover();                          // bus-off 则 stop+start 恢复
		}
	}
}

/**
 * @brief 阻塞等待两路发送队列，仅处理本次就绪的消息
 * @param context 未使用
 * @return Continue=本轮就绪队列处理结束
 */
static TaskResult Task(void* context)
{
	(void)context;

	for (auto& event : events_) {
		event.state = K_POLL_STATE_NOT_READY;
	}

	const int ret = k_poll(events_, static_cast<int>(kCanCount), K_FOREVER);
	if (ret != 0) {
		DUST_LOG_ERR("can poll fail ret=%d", ret);
		return TaskResult::Continue;
	}

	for (std::size_t i = 0; i < kCanCount; ++i)
	{
		if (events_[i].state == K_POLL_STATE_MSGQ_DATA_AVAILABLE) {
			SendPending(channels_[i]);
		}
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
		k_poll_event_init(&events_[i], K_POLL_TYPE_MSGQ_DATA_AVAILABLE, K_POLL_MODE_NOTIFY_ONLY, channels_[i].msgq);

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
 * @brief 启动 CAN TX 线程
 * @return true=成功
 */
bool thread_start()
{
	k_timer_init(&can3_test_timer_, OnCan3TestTimer, nullptr);
	k_timer_start(&can3_test_timer_, K_MSEC(1000), K_MSEC(1000));
	thread_.Start(Task, K_NO_WAIT, ThreadPrio::High, nullptr, "can");
	return true;
}

REGISTER_INIT(thread_init, PreInit, High, HaltOnFail, nullptr, "can_init");
REGISTER_THREAD(thread_start, PreThread, ContinueOnFail, "can_start");

} // namespace thread::can
