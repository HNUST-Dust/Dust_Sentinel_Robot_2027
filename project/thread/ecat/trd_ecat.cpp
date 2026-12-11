/**
 * @file trd_ecat.cpp
 * @author qingyu
 * @brief HPM5E31 EtherCAT PDO 组帧与命令接收
 * @version 0.6
 * @date 2026-11-26
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstring>
#include <zephyr/kernel.h>

#include "pdo_layout.hpp"
#include "gimbal.hpp"
#include "Init_entry.hpp"
#include "ecat_hal_hpm.hpp"
#include "ethercat.hpp"
#include "rtl8201f/phy_rtl8201f.hpp"
#include "log.hpp"
#include "thread.hpp"
#include "remote_to.hpp"
#include "imu_raw.hpp"
#include "chassis.hpp"

namespace instance::ecat {

namespace {

K_MUTEX_DEFINE(pdo_mutex_);
PdoOutputs outputs_ {};
PdoInputs  inputs_  {};

} // namespace

/**
 * @brief 读取最近一次主站下发的 PDO 快照
 * @param outputs 接收快照，不代表命令有效性
 */
void GetOutputs(PdoOutputs& outputs)
{
    k_mutex_lock(&pdo_mutex_, K_FOREVER);
    outputs = outputs_;
    k_mutex_unlock(&pdo_mutex_);
}

/**
 * @brief 读取最近一次下位机生成的 PDO 快照
 * @param inputs 回传快照
 */
void GetInputs(PdoInputs& inputs)
{
    k_mutex_lock(&pdo_mutex_, K_FOREVER);
    inputs = inputs_;
    k_mutex_unlock(&pdo_mutex_);
}

} // namespace instance::ecat

namespace thread::ecat {

using namespace instance::ecat;
using namespace instance::chassis;
using namespace instance::gimbal;

using Slave = ::ecat::EthercatSlave<PdoOutputs, PdoInputs>;

static constexpr uint32_t kCommandTimeoutMs = 50;     // 上位机停更超时 ms；超过即断开并失能

static Thread<4096> thread_  {};
static Slave        slave_   {};

static uint32_t feedback_seq_    = 0;                 // 回传帧序号
static uint32_t last_sm2_count_  = 0;                 // 最近一次 SM2 收帧计数
static uint32_t last_command_ms_ = 0;                 // 最近一次有效命令时间 ms
static uint32_t last_rx_us_      = 0;                 // 最近一次收到下行帧的时刻

static topic::remote_to::Message remote_msg_ {};      // 最近一帧遥控数据

/**
 * @brief 读取当前 MCU 本地时刻（µs，32 位）
 * @return µs 计数
 */
static uint32_t NowUs()
{
    return static_cast<uint32_t>(k_cyc_to_us_floor64(k_cycle_get_64()));
}

/**
 * @brief 从 zbus 取遥控的最新消息
 */
static void ReadTopics()
{
    topic::remote_to::Message remote {};

    if (zbus_chan_read(&pub_remote_to, &remote, K_NO_WAIT) == 0) {
        remote_msg_ = remote;
    }
}

/**
 * @brief 组装本拍 TxPDO：头 + 遥控 + IMU + 四路底盘电机反馈
 * @param inputs 待发送的 PDO
 */
static void FillInputs(PdoInputs& inputs)
{
    inputs = {};

    inputs.header.magic        = kFeedbackMagic;
    inputs.header.feedback_seq = ++feedback_seq_;
    inputs.header.mcu_tick_us  = NowUs();

    inputs.remote.Fill(remote_msg_);

    DUST_LOG_DBG("ecat_remote", "%d,%d,%f,%f,%f,%f,%d,%d",
                 static_cast<int>(inputs.remote.source_seq), static_cast<int>(inputs.remote.sample_tick_us),
                 static_cast<double>(inputs.remote.axis[0]), static_cast<double>(inputs.remote.axis[1]),
                 static_cast<double>(inputs.remote.axis[2]), static_cast<double>(inputs.remote.axis[3]),
                 static_cast<int>(inputs.remote.controls), static_cast<int>(inputs.remote.status));

    // IMU 快照与 PDO 块同布局，整块复制
    static_assert(sizeof(instance::imu::Snapshot) == sizeof(ImuFeedback), "imu slot layout mismatch");
    static_assert(offsetof(instance::imu::Snapshot, tick_us) == offsetof(ImuFeedback, sample_tick_us));
    static_assert(offsetof(instance::imu::Snapshot, seq)     == offsetof(ImuFeedback, source_seq));
    static_assert(offsetof(instance::imu::Snapshot, gyro)    == offsetof(ImuFeedback, gyro));
    static_assert(offsetof(instance::imu::Snapshot, accel)   == offsetof(ImuFeedback, accel));

    std::memcpy(&inputs.imu, &instance::imu::imu_.ReadAll(), sizeof(inputs.imu));

    DUST_LOG_DBG("ecat_imu", "%d,%d,%f,%f,%f,%f,%f,%f",
                 static_cast<int>(inputs.imu.source_seq), static_cast<int>(inputs.imu.sample_tick_us),
                 static_cast<double>(inputs.imu.gyro[0]), static_cast<double>(inputs.imu.gyro[1]),
                 static_cast<double>(inputs.imu.gyro[2]),
                 static_cast<double>(inputs.imu.accel[0]), static_cast<double>(inputs.imu.accel[1]),
                 static_cast<double>(inputs.imu.accel[2]));

    // 底盘快照与 PDO 电机反馈块必须逐字段同布局，才能整块 memcpy
    static_assert(sizeof  (Chassis::Feedback) == sizeof(DjiMotorFeedback), "slot layout mismatch");
    static_assert(offsetof(Chassis::Feedback, status)  == offsetof(DjiMotorFeedback, status));
    static_assert(offsetof(Chassis::Feedback, omega)   == offsetof(DjiMotorFeedback, omega));
    static_assert(offsetof(Chassis::Feedback, current) == offsetof(DjiMotorFeedback, current));
    static_assert(sizeof  (Chassis::Feedback) * Chassis::kCount <= sizeof(inputs.dji_feedback), "too many slots");

    const auto& fb = instance::chassis::chassis_.ReadAll();

    std::memcpy(inputs.dji_feedback, fb, sizeof(fb));

    DUST_LOG_DBG("chassis", "%f,%f,%f,%f,%d,%d,%d,%d",
                 static_cast<double>(fb[0].current), static_cast<double>(fb[1].current),
                 static_cast<double>(fb[2].current), static_cast<double>(fb[3].current),
                 static_cast<int>(fb[0].status), static_cast<int>(fb[1].status),
                 static_cast<int>(fb[2].status), static_cast<int>(fb[3].status));

    // 达妙快照与 PDO 反馈块同布局，整块复制
    static_assert(kGimbalCount == Gimbal::kCount, "dm count mismatch");
    static_assert(sizeof  (Gimbal::Feedback) == sizeof(GimbalFeedback), "dm slot layout mismatch");
    static_assert(offsetof(Gimbal::Feedback, status)   == offsetof(GimbalFeedback, status));
    static_assert(offsetof(Gimbal::Feedback, position) == offsetof(GimbalFeedback, position));
    static_assert(offsetof(Gimbal::Feedback, omega)    == offsetof(GimbalFeedback, omega));
    static_assert(offsetof(Gimbal::Feedback, torque)   == offsetof(GimbalFeedback, torque));
    static_assert(sizeof  (Gimbal::Feedback) * kGimbalCount <= sizeof(inputs.gimbal_feedback), "too many dm slots");

    const auto& gimbal_fb = gimbal_.ReadAll();

    std::memcpy(inputs.gimbal_feedback, gimbal_fb, sizeof(gimbal_fb));

    DUST_LOG_DBG("gimbal_yaw", "%f,%f,%f,%f,%f,%f,%d,%d",
                 static_cast<double>(gimbal_fb[0].position), static_cast<double>(gimbal_fb[0].omega), static_cast<double>(gimbal_fb[0].torque),
                 static_cast<double>(gimbal_fb[1].position), static_cast<double>(gimbal_fb[1].omega), static_cast<double>(gimbal_fb[1].torque),
                 static_cast<int>(gimbal_fb[0].status), static_cast<int>(gimbal_fb[1].status));

    DUST_LOG_DBG("gimbal_pitch", "%f,%f,%f,%f,%f,%f,%d,%d",
                 static_cast<double>(gimbal_fb[2].position), static_cast<double>(gimbal_fb[2].omega), static_cast<double>(gimbal_fb[2].torque),
                 static_cast<double>(gimbal_fb[3].position), static_cast<double>(gimbal_fb[3].omega), static_cast<double>(gimbal_fb[3].torque),
                 static_cast<int>(gimbal_fb[2].status), static_cast<int>(gimbal_fb[3].status));
}

/**
 * @brief 校验 RxPDO 头、维护会话与超时，返回本拍是否允许发送控制
 * @param outputs     主站下发的 PDO
 * @param sm2_count   本拍 SM2 收帧计数，同值命令重复下发也计为更新
 * @param operational 当前是否处于 OP 状态
 * @return true = 会话在、未超时且上位机 flags 允许发送控制指令
 */
static bool DecodeCommand(const PdoOutputs& outputs, uint32_t sm2_count, bool operational)
{
    // 下行帧按上位机布局直读
    const CommandHeader& header = outputs.header;

    if (sm2_count != last_sm2_count_)
    {
        const uint32_t frames = sm2_count - last_sm2_count_;

        last_sm2_count_ = sm2_count;

        const uint32_t now_us = NowUs();
        const uint32_t dt_us  = (last_rx_us_ != 0) ? (now_us - last_rx_us_) : 0;

        last_rx_us_ = now_us;

        DUST_LOG_DBG("ecat_rx_dt", "%d,%d", static_cast<int>(dt_us), static_cast<int>(frames));

        if (operational) {
            last_command_ms_ = k_uptime_get_32();
        }
    }

    const bool alive = operational && (k_uptime_get_32() - last_command_ms_ < kCommandTimeoutMs);

    DUST_LOG_DBG("ecat_cmd", "%d,%d", static_cast<int>(alive), static_cast<int>(feedback_seq_));

    return alive && header.flags;
}

/**
 * @brief 任务单拍：组帧、交换 PDO、校验命令
 * @param context 未使用
 * @return Continue=正常
 */
static TaskResult Task(void* context)
{
    (void)context;

    PdoInputs  inputs  {};
    PdoOutputs outputs {};

    ReadTopics();
    FillInputs(inputs);
    slave_.Poll();

    // 链路状态取门面轮询缓存，不再自己读 MDIO
    const bool link_up = slave_.IsLinkUp(0);

    // PDO 缓冲与 PDI ISR 共用，仅在复制期间屏蔽中断。
    const unsigned int key = irq_lock();

    slave_.SetInputs(inputs);
    outputs = slave_.Outputs();

    const uint32_t sm2_count   = slave_.Sm2Count();
    const bool     operational = link_up && slave_.State() == AlState::Op;

    irq_unlock(key);

    const bool ctrl_allowed = DecodeCommand(outputs, sm2_count, operational);

    DUST_LOG_DBG("ecat_ctrl", "%d,%d,%d,%d,%d", static_cast<int>(ctrl_allowed), 
				 static_cast<int>(outputs.gimbal_command.cmd[0]), static_cast<int>(outputs.gimbal_command.cmd[1]), 
				 static_cast<int>(outputs.gimbal_command.cmd[2]), static_cast<int>(outputs.gimbal_command.cmd[3]));

    if (ctrl_allowed)
    {
		// 云台按每槽 cmd 处理：None 不发 / Normal 力矩 / Enable·Disable 命令帧
        chassis_.Publish(outputs.chassis_command.current);
    	gimbal_.Publish(outputs.gimbal_command);
    }
    else
    {
        chassis_.Publish({});
		gimbal_.Publish({});
    }

    k_mutex_lock(&pdo_mutex_, K_FOREVER);
    outputs_ = outputs;
    inputs_  = inputs;
    k_mutex_unlock(&pdo_mutex_);

    return TaskResult::Continue;
}

/**
 * @brief 初始化 ESC 与 Port0 的 RTL8201F
 * @return true=成功
 */
static bool thread_init()
{
    static ::ecat::EcatEscHpm esc_     {};
    static ::PhyRtl8201f      phy0_    {};

    // 按真实 ESC 端口排列；MDIO 地址由本项目 overlay 的 <1> 提供。
    static ::EcatPhy* const phys[] { &phy0_, nullptr };

    if (!slave_.Init(&esc_, phys)) {
        DUST_LOG_ERR("ecat: init failed");
        return false;
    }

    return true;
}

/**
 * @brief 启动 EtherCAT 线程
 * @return true=成功
 */
static bool thread_start()
{
    thread_.Start(Task, K_MSEC(1), ThreadPrio::High, nullptr, "ecat");
    return true;
}

REGISTER_INIT(thread_init, LateInit, High, HaltOnFail, nullptr, "ecat_init");
REGISTER_THREAD(thread_start, LateThread, ContinueOnFail, "ecat_start");

} // namespace thread::ecat
