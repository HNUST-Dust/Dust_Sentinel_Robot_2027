/**
 * @file ecat_tx_pdo.cpp
 * @author qingyu
 * @brief EtherCAT TxPDO 反馈线格式的填数据实现
 * @version 0.1
 * @date 2026-12-08
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "ecat_tx_pdo.hpp"

namespace topic::ecat_tx_pdo {

/**
 * @brief 用遥控消息填充 TxPDO 遥控反馈
 * @param msg 最近一帧遥控消息
 */
void RemoteFeedback::Fill(const ::topic::remote_to::Message& msg)
{
    using StartMode = ::topic::remote_to::StartMode;

    source_seq     = msg.version;
    sample_tick_us = msg.sample_us;

    axis[0] = msg.chassisx;
    axis[1] = msg.chassisy;
    axis[2] = msg.yaw;
    axis[3] = msg.pitch;

    const ::topic::remote_to::StartMode starts[] {
        msg.start1, msg.start2, msg.start3, msg.start4,
        msg.start5, msg.start6, msg.start7,
    };

    const ::topic::remote_to::SwitchMode switches[] {
        msg.switch1, msg.switch2, msg.switch3, msg.switch4,
    };

    controls = 0;

    for (uint8_t i = 0; i < sizeof(starts) / sizeof(starts[0]); ++i) 
	{
        if (starts[i] == StartMode::On) {
            controls |= static_cast<uint32_t>(1u << i);
        }
    }

    for (uint8_t i = 0; i < sizeof(switches) / sizeof(switches[0]); ++i) 
	{
        const uint32_t val = static_cast<uint8_t>(switches[i]) & 0x03u;
        controls |= val << (7u + i * 2u);
    }

    status = (msg.version != 0) ? 1u : 0u;
}

} // namespace topic::ecat_tx_pdo
