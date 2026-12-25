/**
 * @file trd_can_tx.hpp
 * @brief CAN TX 快速发送接口：有空闲硬件槽时直接写寄存器，满槽时回退后台队列
 */

#pragma once

#include <cstdint>
#include <zephyr/kernel.h>

namespace thread::can {

struct TxStats {
	uint32_t direct_ok;   // 快路径直写硬件槽成功次数
	uint32_t fallback;    // 回退至后台队列次数
	uint32_t drop;        // 兜底队列满丢帧次数
};

/**
 * @brief 优先直写 MCAN 硬件 TX buffer；队列非空或硬件槽全满时入队交由后台线程兜底
 * @param msgq    目标通道队列（&user_can0_msgq / &user_can1_msgq / &user_can3_msgq）
 * @param tx_id   标准帧 CAN ID
 * @param data    8 字节负载
 * @param version 可选序号（仅兜底入队时携带）
 * @return true=已直写或已成功入队，false=兜底队列已满
 */
bool SendFast(k_msgq* msgq, uint16_t tx_id, const uint8_t data[8], uint32_t version = 0);

/**
 * @brief 读取指定通道（0=can0, 1=can1, 2=can3）的快路径发送统计
 */
bool GetTxStats(uint8_t idx, TxStats& out);

} // namespace thread::can
