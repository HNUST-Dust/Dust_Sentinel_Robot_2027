/**
 * @file feeder.hpp
 * @author qingyu
 * @brief 拨弹盘单电机（CAN0，C610 0x204）装配与反馈快照
 * @version 0.1
 * @date 2026-12-22
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include "dji_c6xx.hpp"

namespace instance::feeder {

using namespace motor::dji;

/**
 * @brief 拨弹盘电机装配：CAN0 上 C610 (0x204) 的接收分发与反馈快照
 *
 * 只做电机报文的接收与快照，不做任何控制计算。
 */
class Feeder final
{
public:
    /**
     * @brief 反馈快照（与 TxPDO 的 DjiMotorFeedback 同布局）
     */
#pragma pack(push, 4)
    struct Feedback
    {
        bool    status;        // true = 在线
        uint8_t reserved[3];   // 4 字节对齐填充
        float   omega;         // 输出轴角速度 rad/s
        float   current;       // 实际电流 A
    };
#pragma pack(pop)

    static constexpr uint16_t kRxId        = 0x204;     // C610 反馈 ID
    static constexpr uint8_t  kFrameSlot   = 3;         // 对应控制帧 0x200 的第 4 槽（data[6..7]）
    static constexpr uint32_t kOnlineAgeMs = 100;       // 在线判定阈值 ms

    bool            Init();                             // 配置 C610（CAN0 由 can_tx 线程初始化）
    const Feedback& Read();                             // 维护并读取最新反馈快照
    void            OnRx(uint8_t* data);                // CAN 接收分发（ISR 上下文）
    void            Publish(int16_t current_raw);       // 发布 0x200 槽 3 电流到 can0 发送队列

private:
    DjiC610  motor_      {};
    Feedback fb_         {};
    uint32_t last_rx_us_ = 0;
    uint32_t tx_version_ = 0;
    bool     ready_      = false;
};

inline Feeder feeder_;                                  // 模块唯一实例

static_assert(sizeof(Feeder::Feedback) == 12, "Feedback must match PDO motor slot");

} // namespace instance::feeder
