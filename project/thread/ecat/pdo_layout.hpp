/**
 * @file pdo_layout.hpp
 * @author qingyu
 * @brief EtherCAT PDO 布局：双向 256 B，TxPDO 含四路底盘电机反馈
 * @version 1.3
 * @date 2026-11-26
 *
 * @copyright Copyright (c) 2026
 *
 */

#pragma once

#include <cstdint>
#include <type_traits>

#include "ecat_tx_pdo.hpp"
#include "ecat_rx_pdo.hpp"
#include "chassis.hpp"

namespace instance::ecat {

// 协议常量
static constexpr uint32_t kFeedbackMagic  		 = 0x31424450;     // "PDB1"
static constexpr uint32_t kCommandMagic   		 = 0x31434D43;     // "CMC1"
static constexpr uint16_t kProtoMajor     		 = 1;
static constexpr uint16_t kProtoMinor     		 = 0;
static constexpr uint16_t kSlotMapVersion 		 = 1;
static constexpr uint16_t kPdoBytes       		 = 256;

#pragma pack(push, 1)

/**
 * @brief TxPDO 头：下位机回传状态
 */
struct FeedbackHeader
{
    uint32_t magic;                    // 固定 0x31424450（ASCII "PDB1"）
    uint16_t proto_major;              // 协议主版本，本版 1
    uint16_t proto_minor;              // 协议次版本，本版 0
    uint32_t mcu_boot_id;              // 每次上电重新生成，主站据此判断从站重启
    uint32_t feedback_seq;             // 每 1 ms 自增，溢出回绕
    uint32_t mcu_tick_us;              // 本帧组帧时刻，MCU 本地 µs
    uint16_t accepted_host_session;    // 当前被接纳的主机会话号；0 = 无有效会话
    uint16_t status_flags;             // bit0 = 已接纳会话；其余保留为 0
};

/**
 * @brief 用线程状态填充 TxPDO 反馈头
 * @param hdr     待填充的 FeedbackHeader
 * @param boot_id 本次上电标识
 * @param seq     本帧回传序号
 * @param session 当前被接纳的主机会话号
 * @param tick_us 本帧组帧时刻，MCU 本地 µs
 */
#define FILL_FEEDBACK_HEADER(hdr, boot_id, seq, session, tick_us)     \
    do {                                                              \
        (hdr).magic                 = kFeedbackMagic;                 \
        (hdr).proto_major           = kProtoMajor;                    \
        (hdr).proto_minor           = kProtoMinor;                    \
        (hdr).mcu_boot_id           = (boot_id);                      \
        (hdr).feedback_seq          = (seq);                          \
        (hdr).mcu_tick_us           = (tick_us);                      \
        (hdr).accepted_host_session = (session);                      \
        (hdr).status_flags          = ((session) != 0) ? 1u : 0u;     \
    } while (0)

/**
 * @brief RxPDO 头：上位机命令
 */
struct CommandHeader
{
    uint32_t magic;                    // 必须 0x31434D43（ASCII "CMC1"）
    uint16_t proto_major;              // 协议主版本，必须 1
    uint16_t proto_minor;              // 协议次版本，必须 0
    uint16_t byte_length;              // 整帧长度，必须 256
    uint16_t slot_map_version;         // 槽位映射版本，必须 1
    uint16_t host_session;             // 主机会话号，同一会话生命周期内保持不变
    uint32_t lease_us;                 // 租约上限，µs；从站侧再夹一层
    uint32_t compute_time_us;          // 主站控制计算耗时，诊断用
    bool     flags;                    // 允许发送控制指令（true = 允许）
};

using namespace topic::ecat_tx_pdo;
using namespace topic::ecat_rx_pdo;

// 帧内偏移（整帧布局归本层，topic 只描述自己那块）
static constexpr uint16_t kRemoteOffset        = sizeof(FeedbackHeader);
static constexpr uint16_t kImuOffset           = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset = kImuOffset + sizeof(ImuFeedback);

static constexpr uint16_t kMotorCommandOffset  = sizeof(CommandHeader);

// 全机 DJI 电机总数；当前只有底盘四个轮电机，后续其他部位的 DJI 电机加进来直接求和
static constexpr uint8_t  kDjiMotorCount 	   = chassis::Chassis::kWheelCount;

// 达妙电机槽数：大 yaw / 小 yaw / 上 pitch / 下 pitch
static constexpr uint8_t  kGimbalCount  	   = 4;

// 电机块偏移
static constexpr uint16_t kGimbalFeedbackOffset = kMotorFeedbackOffset + sizeof(DjiMotorFeedback) * kDjiMotorCount;
static constexpr uint16_t kGimbalCommandOffset  = kMotorCommandOffset  + sizeof(ChassisCommand);

// 保留区长度：由总长与已用块推导，不写死
static constexpr uint16_t kInputsPaddingBytes  = kPdoBytes - kGimbalFeedbackOffset - sizeof(GimbalFeedback) * kGimbalCount;
static constexpr uint16_t kOutputsReservedBytes = kPdoBytes - kGimbalCommandOffset - sizeof(GimbalCommand);

/**
 * @brief TxPDO：下位机 → 上位机，256 B
 */
struct PdoInputs
{
    FeedbackHeader    header;
    RemoteFeedback	  remote;
    ImuFeedback    	  imu;
    DjiMotorFeedback  dji_motor_feedback[kDjiMotorCount];   	// 槽 0–3 对应 CAN ID 0x201–0x204
    GimbalFeedback    gimbal_feedback[kGimbalCount];     		// 偏移 138
    uint8_t       	  padding[kInputsPaddingBytes];  			// 补齐到 256 B
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B
 */
struct PdoOutputs
{
    CommandHeader  	  header;              						// 偏移 0
    ChassisCommand 	  chassis_command;     						// 偏移 23
    GimbalCommand 	  gimbal_command;  							// 偏移 31（四槽力矩 16 B + 每槽 cmd 4 B）
    uint8_t       	  reserved[kOutputsReservedBytes];  		// 补齐到 256 B
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(std::is_trivially_copyable_v<FeedbackHeader>);
static_assert(std::is_trivially_copyable_v<CommandHeader>);

static_assert(sizeof(FeedbackHeader) == 24);
static_assert(sizeof(CommandHeader)  == 23);

static_assert(sizeof(PdoOutputs) == kPdoBytes, "RxPDO must be 256 bytes");
static_assert(sizeof(PdoInputs)  == kPdoBytes, "TxPDO must be 256 bytes");

static_assert(offsetof(PdoInputs, gimbal_feedback) == kGimbalFeedbackOffset);
static_assert(offsetof(PdoOutputs, gimbal_command) == kGimbalCommandOffset);

} // namespace instance::ecat
