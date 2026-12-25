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
#include "feeder.hpp"
#include "gimbal.hpp"

namespace instance::ecat {

// 协议常量
static constexpr uint32_t kFeedbackMagic  		 = 0x31424450;     // "PDB1"
static constexpr uint32_t kCommandMagic   		 = 0x31434D43;     // "CMC1"
static constexpr uint16_t kSlotMapVersion 		 = 1;
static constexpr uint16_t kPdoBytes       		 = 256;

#pragma pack(push, 4)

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
 * @brief RxPDO 头：上位机命令（12 B，4 字节自然对齐）
 */
struct CommandHeader
{
    uint32_t magic;                    // +0: 必须 0x31434D43（ASCII "CMC1"）
    uint16_t byte_length;              // +4: 整帧长度，必须 256
    uint8_t  flags;                    // +6: 允许发送控制指令（non-zero = 允许）
    uint8_t  node_cmd;                 // +7: 节点控制：0=正常，1=软复位进入 Bootloader，2=上位机退出下线
    uint32_t compute_time_us;          // +8: 主站控制计算耗时，诊断用
};

using namespace topic::ecat_tx_pdo;
using namespace topic::ecat_rx_pdo;
using namespace topic::boot_state;

// 帧内电机槽数配置
static constexpr uint8_t  kDjiMotorCount  = chassis::Chassis::kCount;    // 底盘 DJI 轮电机（CAN1 0x201–0x204）
static constexpr uint8_t  kFrictionCount  = friction::Friction::kCount;  // 摩擦轮 DJI 电机（CAN3 0x201–0x202）
static constexpr uint8_t  kGimbalCount    = gimbal::Gimbal::kCount;      // 云台达妙电机（大/小 yaw、上/下 pitch）

// 帧内偏移（整帧布局归本层，相关模块连续分组排列）
static constexpr uint16_t kRemoteOffset         = sizeof(FeedbackHeader);
static constexpr uint16_t kImuOffset            = kRemoteOffset + sizeof(RemoteFeedback);
static constexpr uint16_t kMotorFeedbackOffset  = kImuOffset + sizeof(ImuFeedback);
static constexpr uint16_t kFrictionFbOffset     = kMotorFeedbackOffset + sizeof(DjiMotorFeedback) * kDjiMotorCount;
static constexpr uint16_t kFeederFbOffset       = kFrictionFbOffset + sizeof(DjiMotorFeedback) * kFrictionCount;
static constexpr uint16_t kGimbalFeedbackOffset = kFeederFbOffset + sizeof(DjiMotorFeedback);
static constexpr uint16_t kFwInfoOffset         = kGimbalFeedbackOffset + sizeof(GimbalFeedback) * kGimbalCount;

static constexpr uint16_t kMotorCommandOffset   = sizeof(CommandHeader);
static constexpr uint16_t kGimbalCommandOffset  = kMotorCommandOffset + sizeof(ChassisCommand) + sizeof(FrictionCommand) + sizeof(FeederCommand);

// 保留区长度：由总长与已用块推导，不写死
static constexpr uint16_t kFwInfoBytes          = sizeof(uint32_t) * 2 + 4 + sizeof(uint64_t);
static constexpr uint16_t kInputsPaddingBytes   = kPdoBytes - kFwInfoOffset - kFwInfoBytes;
static constexpr uint16_t kOutputsReservedBytes = kPdoBytes - kGimbalCommandOffset - sizeof(GimbalCommand);

/**
 * @brief TxPDO：下位机 → 上位机，256 B（全字段 4/8 字节自然对齐）
 */
struct PdoInputs
{
    // 1. 公共帧头与传感器
    FeedbackHeader    header;                               // +0   (16 B): 魔数/序号/模式/状态/时间戳
    RemoteFeedback    remote;                               // +16  (32 B): 遥控器反馈
    ImuFeedback       imu;                                  // +48  (32 B): IMU 反馈

    // 2. 电机反馈（DJI 连续，后接达妙云台）
    DjiMotorFeedback  dji_feedback[kDjiMotorCount];         // +80  (48 B): 底盘四轮（CAN1 0x201–0x204）
    DjiMotorFeedback  friction_feedback[kFrictionCount];    // +128 (24 B): 摩擦轮双电机（CAN3 0x201–0x202）
    DjiMotorFeedback  feeder_feedback;                      // +152 (12 B): 拨弹盘单电机（CAN0 0x204）
    GimbalFeedback    gimbal_feedback[kGimbalCount];        // +164 (64 B): 云台四颗达妙

    // 3. 固件与 OTA 信息
    uint32_t          fw_version;                           // +228 (4 B):  (dirty<<24)|(major<<16)|(minor<<8)|patch
    uint32_t          git_hash;                             // +232 (4 B):  Git 8 位短 hash
    FlashSource       flash_source;                         // +236 (1 B):  0=Unknown, 1=Ota, 2=Manual
    uint8_t           fw_reserved[3];                       // +237 (3 B):  8 字节对齐填充
    uint64_t          ota_timestamp;                        // +240 (8 B):  最近一次 OTA 上位机时间戳

    // 4. 尾部对齐填充
    uint8_t           padding[kInputsPaddingBytes];         // +248 (8 B):  补齐到 256 B
};

/**
 * @brief RxPDO：上位机 → 下位机，256 B（全字段 4 字节自然对齐）
 */
struct PdoOutputs
{
    // 1. 命令帧头
    CommandHeader     header;                               // +0  (12 B): 魔数/长度/使能/节点命令/耗时

    // 2. 电机控制（DJI 连续，后接达妙云台）
    ChassisCommand    chassis_command;                      // +12 (8 B):  底盘四轮电流（CAN1 0x200）
    FrictionCommand   friction_command;                     // +20 (4 B):  摩擦轮电流（CAN3 0x200）
    FeederCommand     feeder_command;                       // +24 (4 B):  拨弹盘电流（CAN0 0x200 槽 3）
    GimbalCommand     gimbal_command;                       // +28 (20 B): 云台四槽力矩 + 命令

    // 3. 尾部保留区
    uint8_t           reserved[kOutputsReservedBytes];      // +48 (208 B): 补齐到 256 B
};

#pragma pack(pop)

static_assert(sizeof(float) == 4);
static_assert(std::is_trivially_copyable_v<FeedbackHeader>);
static_assert(std::is_trivially_copyable_v<CommandHeader>);

static_assert(sizeof(FeedbackHeader) == 16);
static_assert(sizeof(CommandHeader)  == 12);

static_assert(offsetof(PdoInputs, remote)            == 16);
static_assert(offsetof(PdoInputs, imu)               == 48);
static_assert(offsetof(PdoInputs, dji_feedback)      == 80);
static_assert(offsetof(PdoInputs, friction_feedback) == 128);
static_assert(offsetof(PdoInputs, feeder_feedback)   == 152);
static_assert(offsetof(PdoInputs, gimbal_feedback)   == 164);
static_assert(offsetof(PdoInputs, fw_version)        == 228);
static_assert(offsetof(PdoInputs, git_hash)          == 232);
static_assert(offsetof(PdoInputs, flash_source)      == 236);
static_assert(offsetof(PdoInputs, ota_timestamp)     == 240);

static_assert(offsetof(PdoOutputs, chassis_command)  == 12);
static_assert(offsetof(PdoOutputs, friction_command) == 20);
static_assert(offsetof(PdoOutputs, feeder_command)   == 24);
static_assert(offsetof(PdoOutputs, gimbal_command)   == 28);

static_assert(sizeof(PdoOutputs) == kPdoBytes, "RxPDO must be 256 bytes");
static_assert(sizeof(PdoInputs)  == kPdoBytes, "TxPDO must be 256 bytes");

static_assert(offsetof(PdoInputs, gimbal_feedback) == kGimbalFeedbackOffset);
static_assert(offsetof(PdoOutputs, gimbal_command) == kGimbalCommandOffset);

} // namespace instance::ecat
