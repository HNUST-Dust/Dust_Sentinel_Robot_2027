/**
 * @file chassis.hpp
 * @author qingyu
 * @brief 底盘四电机（C620）装配与反馈快照
 * @version 0.1
 * @date 2026-11-25
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include "dji_c6xx.hpp"
#include "dji_group.hpp"

namespace instance::chassis {

using namespace motor::dji;

/**
 * @brief 底盘四电机装配：CAN1 上 C620 的接收分发与反馈快照
 *
 * 只做电机报文的接收与快照，不做任何控制计算。
 */
class Chassis final
{
public:
    /**
     * @brief 单槽反馈快照（与 TxPDO 的 DjiMotorFeedback 同布局）
     */
#pragma pack(push, 4)
    struct Feedback
    {
        bool    status;        // true = 在线（槽位 = 数组下标）
        uint8_t reserved[3];   // 4 字节对齐填充
        float   omega;         // 轮角速度 rad/s
        float   current;       // 实际电流 A
    };
#pragma pack(pop)

    static constexpr uint8_t  kCount  = 4;         			// 底盘轮数
    static constexpr uint16_t kRxIdBase    = 0x201;     			// C620 反馈 ID 基准
    static constexpr uint32_t kOnlineAgeMs = 100;       			// 在线判定阈值 ms

    bool 	 Init();                                        		// 配置四个 C620（CAN1 由 can_tx 线程初始化）
    Feedback Read(uint8_t slot) const;                  			// 读取指定槽反馈快照（最近一次 ReadAll 的结果）
    const Feedback (&ReadAll())[kCount];           			// 维护整组快照并返回，用于整块复制
    uint16_t AgeMs(uint8_t slot) const;                 			// 距该槽最近一次反馈的 ms
    uint8_t  OnlineMask() const;                        			// 整组在线位图，bit i = 槽 i 在线
    void 	 OnRx(uint8_t slot, uint8_t* data);             		// CAN 接收分发（ISR 上下文）
    void 	 Publish(const int16_t (&current)[kCount]);		// 发布 0x200 电流到 can1 发送队列

private:
    DjiGroup<DjiC620, kCount> motors_ {};          // 四颗 C620 模板组
    Feedback fb_[kCount] {};                       // 按 PDO 布局维护的整组快照
};

inline Chassis chassis_;                                // 模块唯一实例

static_assert(sizeof(Chassis::Feedback) == 12, "Feedback must match PDO motor slot");

} // namespace instance::chassis
