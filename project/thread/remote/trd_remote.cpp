/**
 * @file trd_remote.cpp
 * @author qingyu
 * @brief 遥控器线程 — UART 接收，交给 remote 模块解析
 * @version 0.2
 * @date 2026-10-19
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma message "Compiling Thread/Remote"

#include "remote.hpp"
#include "Init_entry.hpp"
#include "uart.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "remote_to.hpp"
#include <zephyr/kernel.h>

namespace thread::remote {

static ::remote::Remote remote_ {};

bool thread_init()
{
    static UartDma rx {};

    constexpr uint16_t kTimeoutMs = 1000;

    // 初始参数（DR16），协议切换时由 remote 模块 Reconfigure 成对应协议的线路参数
    UartDma::Config cfg 
	{
        .line_cfg = {
            .baudrate  = 100000,
            .parity    = UART_CFG_PARITY_EVEN,
            .stop_bits = UART_CFG_STOP_BITS_2,
            .data_bits = UART_CFG_DATA_BITS_8,
            .flow_ctrl = UART_CFG_FLOW_CTRL_NONE,
        },
        .base_cfg = { .rx_timeout = kTimeoutMs },
    };

    if (!rx.Init(DEVICE_DT_GET(DT_ALIAS(remote_uart)), cfg)) {
        DUST_LOG_ERR("uart init failed");
        return false;
    }

    remote_.Init(rx);
	
    return true;
}

bool thread_start()
{
    return remote_.Start(ThreadPrio::High);
}

static void CmdRemote(uint8_t* args)
{
    (void)args;
    topic::remote_to::Message msg {};
    topic::remote_to::Read(msg);
    DUST_LOG_RAW("remote: ver=%u ch=(%.2f,%.2f,%.2f,%.2f) sw=(%u,%u,%u,%u) st=(%u,%u,%u,%u,%u,%u,%u)",
        static_cast<unsigned>(msg.version),
        static_cast<double>(msg.chassisx),
        static_cast<double>(msg.chassisy),
        static_cast<double>(msg.yaw),
        static_cast<double>(msg.pitch),
        static_cast<unsigned>(msg.switch1),
        static_cast<unsigned>(msg.switch2),
        static_cast<unsigned>(msg.switch3),
        static_cast<unsigned>(msg.switch4),
        static_cast<unsigned>(msg.start1),
        static_cast<unsigned>(msg.start2),
        static_cast<unsigned>(msg.start3),
        static_cast<unsigned>(msg.start4),
        static_cast<unsigned>(msg.start5),
        static_cast<unsigned>(msg.start6),
        static_cast<unsigned>(msg.start7));
}

REGISTER_SHELL_CMD("remote", "show remote snapshot status", CmdRemote);

REGISTER_INIT(thread_init, EarlyInit, High, HaltOnFail, nullptr, "remote_init");
REGISTER_THREAD(thread_start, EarlyThread, ContinueOnFail, "remote_start");

} // namespace thread::remote
