/**
 * @file Irq_handlers.hpp
 * @author qingyu
 * @brief 用户区 CAN 接收分发——总线编号与回调声明
 * @version 0.1
 * @date 2026-12-14
 */

#pragma once

#include <zephyr/drivers/can.h>
#include "Irq_handlers.h"

#define USER_RX_CAN0 0
#define USER_RX_CAN1 1
#define USER_RX_CAN2 2
#define USER_RX_CAN3 3

void user_can0_rx_callback(can_frame& frame, void* user_data);
void user_can1_rx_callback(can_frame& frame, void* user_data);
void user_can2_rx_callback(can_frame& frame, void* user_data);
void user_can3_rx_callback(can_frame& frame, void* user_data);
