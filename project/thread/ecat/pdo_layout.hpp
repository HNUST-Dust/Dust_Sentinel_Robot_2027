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
#include "boot_state.hpp"
#include "chassis.hpp"
#include "friction.hpp"
#include "gimbal.hpp"

namespace instance::ecat {

// 协议常量
static constexpr uint32_t kFeedbackMagic  		 = 0x31424450;     // "PDB1"
static constexpr uint32_t kCommandMagic   		 = 0x31434D43;     // "CMC1"
static constexpr uint16_t kSlotMapVersion 		 = 1;
static constexpr uint16_t kPdoBytes       		 = 256;

#pragma pack(push, 1)

/**
 * @brief TxPDO 头：下位机回传状态
 */
struct FeedbackHeader
{
    uint32_t magic;                    			// +0:  固定 0x31424450（ASCII "PDB1"）
    uint32_t feedback_seq;             			// +4:  每次 TxPDO 输入映射 +1（自然回绕）
    topic::boot_state::NodeMode  node_mode;   	// +8:  节点模式（2=App，与 Bootloader 公共头对齐）
    topic::boot_state::BootState boot_state;  	// +9:  当前持久化状态（与 Bootloader 公共头对齐）
    uint16_t reserved;                 			// +10: 保留对齐
    uint32_t mcu_tick_us;              			// +12: 映射时刻，读取 IMU 快照后取 MCU 本地 µs
};

/**
 * @brief RxPDO 头：上位机命令
 */
struct CommandHeader
{
    uint32_t magic;                    // 必须 0x31434D43（ASCII "CMC1"）
    uint16_t byte_length;              // 整帧长度，必须 256
    uint32_t compute_time_us;          // 主站控制计算耗时，诊断用
    bool     flags;                    // 允许发送控制指令（true = 允许）
    uint8_t  node_cmd;                 // 节点控制：0=正常，1=软复位进入 Bootloader
};

using namespace topic::ecat_tx_pdo;
using namespace topic::ecat_rx_pdo;

// 帧内偏移（整帧布局归本层，topic 只描述自己那块）
static constexpr uint16_t kRemoteOffset         = sizeof(FeedbackHeader);
static constexpr uint16_t kImuOffset            = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset  = kImuOffset + sizeof(ImuFeedback);

static constexpr uint16_t kMotorCommandOffset   = sizeof(CommandHeader);

// 全机 DJI 电机总数；当前只有底盘四个轮电机， 后续其他部位的 DJI 电机加进来直接求和
static constexpr uint8_t  kDjiMotorCount 	    = chassis::Chassis::kCount;

// 达妙电机槽数：大 yaw / 小 yaw / 上 pitch / 下 pitch
static constexpr uint8_t  kGimbalCount  	    = gimbal::Gimbal::kCount;

// 摩擦轮 DJI 电机槽数：CAN3 0x201 / 0x202
static constexpr uint8_t  kFrictionCount        = friction::Friction::kCount;

// 电机块偏移
static constexpr uint16_t kGimbalFeedbackOffset = kMotorFeedbackOffset  + sizeof(DjiMotorFeedback) * kDjiMotorCount;
static constexpr uint16_t kGimbalCommandOffset  = kMotorCommandOffset   + sizeof(ChassisCommand);

// 保留区长度：由总长与已用块推导，不写死
static constexpr uint16_t kFwVersionOffset      = kGimbalFeedbackOffset + sizeof(GimbalFeedback)   * kGimbalCount;
static constexpr uint16_t kInputsPaddingBytes   = kPdoBytes - kFwVersionOffset - sizeof(uint32_t) * 2 - sizeof(topic::boot_state::FlashSource) - sizeof(uint64_t) - sizeof(DjiMotorFeedback) * kFrictionCount;
static constexpr uint16_t kOutputsReservedBytes = kPdoBytes - kGimbalCommandOffset - sizeof(GimbalCommand) - sizeof(FrictionCommand);

/**
 * @brief TxPDO：下位机 → 上位机，256 B
 */
struct PdoInputs
{
    FeedbackHeader    header;
    RemoteFeedback	  remote;
    ImuFeedback    	  imu;
    DjiMotorFeedback  dji_feedback[kDjiMotorCount];   			// 槽 0–3 对应 CAN ID 0x201–0x204
    GimbalFeedback    gimbal_feedback[kGimbalCount];     		// 偏移 113
    uint32_t                        fw_version;                 // 偏移 165：(dirty<<24)|(major<<16)|(minor<<8)|patch
    uint32_t                        git_hash;                   // 偏移 169：Git 8 位短 hash
    topic::boot_state::FlashSource  flash_source;               // 偏移 173：0=Unknown, 1=Ota, 2=Manual
    uint64_t                        ota_timestamp;              // 偏移 174：最近一次 OTA 上位机时间戳
    DjiMotorFeedback                friction_feedback[kFrictionCount]; // 偏移 182：CAN3 摩擦轮 0x201–0x202（18 B）
    uint8_t                         padding[kInputsPaddingBytes]; // 补齐到 256 B
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B
 */
struct PdoOutputs
{
    CommandHeader  	 header;              						// 偏移 0
    ChassisCommand 	 chassis_command;     						// 偏移 12
    GimbalCommand 	 gimbal_command;  							// 偏移 20（四槽力矩 16 B + 每槽 cmd 4 B）
    FrictionCommand  friction_command;                          // 偏移 40（两颗摩擦轮目标电流 4 B）
    uint8_t       	 reserved[kOutputsReservedBytes];  			// 补齐到 256 B
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(std::is_trivially_copyable_v<FeedbackHeader>);
static_assert(std::is_trivially_copyable_v<CommandHeader>);

static_assert(sizeof(FeedbackHeader) == 16);
static_assert(sizeof(CommandHeader)  == 12);

static_assert(sizeof(PdoOutputs) == kPdoBytes, "RxPDO must be 256 bytes");
static_assert(sizeof(PdoInputs)  == kPdoBytes, "TxPDO must be 256 bytes");

static_assert(offsetof(PdoInputs, gimbal_feedback) == kGimbalFeedbackOffset);
static_assert(offsetof(PdoOutputs, gimbal_command) == kGimbalCommandOffset);

} // namespace instance::ecat
