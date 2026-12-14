/**
 * @file remote_map_sbus.cpp
 * @author qingyu
 * @brief SBUS 遥控映射 — 覆盖框架默认后处理
 * @version 0.1
 * @date 2026-11-13
 *
 * @copyright Copyright (c) 2026
 *
 */

#include "sbus.hpp"

namespace sbus {

namespace {

topic::remote_to::SwitchMode MapThreePos(ThreePos pos)
{
    switch (pos) {
        case ThreePos::Up:   return topic::remote_to::SwitchMode::Up;
        case ThreePos::Down: return topic::remote_to::SwitchMode::Down;
        case ThreePos::Mid:
        default:             return topic::remote_to::SwitchMode::Mid;
    }
}

} // namespace

/**
 * @brief SBUS 后处理：sa -> start1（上关下开），sb -> switch1，sc -> switch2
 * @param in   协议输出
 * @param out  已被默认映射填好的业务消息
 */
void FillOutputData(const OutputData& in, topic::remote_to::Message& out)
{
    out.start1  = (in.sw.sa == TwoPos::Up) ? topic::remote_to::StartMode::Off : topic::remote_to::StartMode::On;
    out.switch1 = MapThreePos(in.sw.sb);
    out.switch2 = MapThreePos(in.sw.sc);
}

} // namespace sbus
