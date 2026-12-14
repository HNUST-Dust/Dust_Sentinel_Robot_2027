/**
 * @file remote_map_dr16.cpp
 * @author qingyu
 * @brief DR16 遥控映射 — 覆盖框架默认后处理
 * @version 0.1
 * @date 2026-11-01
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "dr16.hpp"

namespace dr16 {

namespace {

topic::remote_to::SwitchMode MapSwitch(uint8_t sw)
{
    switch (sw) {
        case SWITCH_UP:   return topic::remote_to::SwitchMode::Up;
        case SWITCH_DOWN: return topic::remote_to::SwitchMode::Down;
        case SWITCH_MID:
        default:          return topic::remote_to::SwitchMode::Mid;
    }
}

} // namespace

/**
 * @brief DR16 后处理：sw1 -> start1（上关下开），sw2 -> switch1
 * @param in   协议输出
 * @param out  已被默认映射填好的业务消息
 */
void FillOutputData(const OutputData& in, topic::remote_to::Message& out)
{
    out.start1  = (in.sw.sw1 == SWITCH_UP) ? topic::remote_to::StartMode::Off : topic::remote_to::StartMode::On;
    out.switch1 = MapSwitch(in.sw.sw2);
}

} // namespace dr16
