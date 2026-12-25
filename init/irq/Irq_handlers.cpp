/**
 * @file Irq_handlers.cpp
 * @author qingyu
 * @brief 用户区 CAN 接收分发——遍历链接段并按 ID 派发
 * @version 0.1
 * @date 2026-12-14
 */

#include "Irq_handlers.hpp"

extern const CanRxEntry __can_rx0_start[];
extern const CanRxEntry __can_rx0_end[];
extern const CanRxEntry __can_rx1_start[];
extern const CanRxEntry __can_rx1_end[];
extern const CanRxEntry __can_rx2_start[];
extern const CanRxEntry __can_rx2_end[];
extern const CanRxEntry __can_rx3_start[];
extern const CanRxEntry __can_rx3_end[];

namespace {

__attribute__((section(".isr")))
void DispatchCanRx(const CanRxEntry* start, const CanRxEntry* end, can_frame& frame)
{
    for (const CanRxEntry* entry = start; entry < end; ++entry) {
        if (entry->id == frame.id && entry->handler != nullptr) {
            entry->handler(frame.data);
        }
    }
}

} // namespace

__attribute__((section(".isr")))
void user_can0_rx_callback(can_frame& frame, void* user_data)
{
    (void)user_data;
    DispatchCanRx(__can_rx0_start, __can_rx0_end, frame);
}

__attribute__((section(".isr")))
void user_can1_rx_callback(can_frame& frame, void* user_data)
{
    (void)user_data;
    DispatchCanRx(__can_rx1_start, __can_rx1_end, frame);
}

__attribute__((section(".isr")))
void user_can2_rx_callback(can_frame& frame, void* user_data)
{
    (void)user_data;
    DispatchCanRx(__can_rx2_start, __can_rx2_end, frame);
}

__attribute__((section(".isr")))
void user_can3_rx_callback(can_frame& frame, void* user_data)
{
    (void)user_data;
    DispatchCanRx(__can_rx3_start, __can_rx3_end, frame);
}
