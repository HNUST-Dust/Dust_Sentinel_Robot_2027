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

extern "C" {

#include "hpm_soc.h"
#include "hpm_ppor_drv.h"

}

#include "pdo_layout.hpp"
#include "boot_confirm.hpp"
#include "gimbal.hpp"
#include "Init_entry.hpp"
#include "ecat_hal_hpm.hpp"
#include "ethercat.hpp"
#include "rtl8201f/phy_rtl8201f.hpp"
#include "log.hpp"
#include "shell_cmd.hpp"
#include "thread.hpp"
#include "remote_to.hpp"
#include "imu_raw.hpp"
#include "chassis.hpp"
#include "friction.hpp"
#include "feeder.hpp"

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
 * @brief 读取最近一次完成输入映射的 PDO 快照
 * @param inputs 回传快照
 */
void GetInputs(PdoInputs& inputs)
{
    const unsigned int key = irq_lock();
    inputs = inputs_;
    irq_unlock(key);
}

} // namespace instance::ecat

namespace thread::ecat {

using namespace instance::imu;
using namespace instance::ecat;
using namespace instance::gimbal;
using namespace instance::chassis;
using namespace instance::friction;
using namespace instance::feeder;

using Slave = ::ecat::EthercatSlave<PdoOutputs, PdoInputs>;

static constexpr uint32_t kCommandTimeoutMs = 50;     // 上位机停更超时 ms；超过即断开并失能

static Thread<4096> thread_     {};
static Slave        slave_      {};
static k_timer      tick_timer_ {};
static k_sem        tick_sem_   {};
static instance::boot_confirm::BootConfirm boot_confirm_ {};

static uint32_t feedback_seq_    = 0;                 // 回传帧序号
static uint32_t last_sm2_count_  = 0;                 // 最近一次 SM2 收帧计数
static uint32_t last_command_ms_ = 0;                 // 最近一次有效命令时间 ms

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
 * @brief TxPDO 映射前刷新 IMU 和帧头，保存本次回传快照
 * @param inputs 线程已填好遥控和电机反馈的 PDO
 */
static void UpdateInputs(PdoInputs& inputs)
{
    // IMU 快照与 PDO 块同布局，整块复制
    static_assert(sizeof(Snapshot) == sizeof(ImuFeedback), "imu slot layout mismatch");
    static_assert(offsetof(Snapshot, tick_us) == offsetof(ImuFeedback, sample_tick_us));
    static_assert(offsetof(Snapshot, seq)     == offsetof(ImuFeedback, source_seq));
    static_assert(offsetof(Snapshot, gyro)    == offsetof(ImuFeedback, gyro));
    static_assert(offsetof(Snapshot, accel)   == offsetof(ImuFeedback, accel));

    Snapshot imu_snap {};
    imu_.ReadSnapshot(imu_snap);
    std::memcpy(&inputs.imu, &imu_snap, sizeof(inputs.imu));

    inputs.header.magic        = kFeedbackMagic;
    inputs.header.feedback_seq = ++feedback_seq_;
    inputs.header.node_mode    = ::topic::boot_state::NodeMode::App;
    inputs.header.boot_state   = boot_confirm_.State();
    inputs.header.mcu_tick_us  = NowUs();
    inputs.fw_version          = APP_FW_VERSION;                // 编译期 CMake 注入版本号
    inputs.git_hash            = APP_GIT_HASH;                  // 编译期 CMake 注入 Git 短 hash
    inputs.flash_source        = boot_confirm_.Source();        // 当前固件烧录来源 (Ota / Manual)
    inputs.ota_timestamp       = boot_confirm_.OtaTimestamp();  // 最近一次 OTA 时间戳

    inputs_ = inputs;
}

/**
 * @brief 线程侧准备遥控、底盘和云台反馈
 * @param inputs 待提交的 PDO
 */
static void FillInputs(PdoInputs& inputs)
{
    inputs.remote.Fill(remote_msg_);

    // 底盘快照与 PDO 电机反馈块必须逐字段同布局，才能整块 memcpy
    static_assert(sizeof  (Chassis::Feedback) == sizeof(DjiMotorFeedback), "slot layout mismatch");
    static_assert(offsetof(Chassis::Feedback, status)  == offsetof(DjiMotorFeedback, status));
    static_assert(offsetof(Chassis::Feedback, omega)   == offsetof(DjiMotorFeedback, omega));
    static_assert(offsetof(Chassis::Feedback, current) == offsetof(DjiMotorFeedback, current));
    static_assert(sizeof  (Chassis::Feedback) * Chassis::kCount <= sizeof(inputs.dji_feedback), "too many slots");

    const auto& fb = chassis_.ReadAll();

    std::memcpy(inputs.dji_feedback, fb, sizeof(fb));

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

    // 摩擦轮快照与 PDO 电机反馈块同布局，整块复制
    static_assert(sizeof  (Friction::Feedback) == sizeof(DjiMotorFeedback), "friction slot layout mismatch");
    static_assert(offsetof(Friction::Feedback, status)  == offsetof(DjiMotorFeedback, status));
    static_assert(offsetof(Friction::Feedback, omega)   == offsetof(DjiMotorFeedback, omega));
    static_assert(offsetof(Friction::Feedback, current) == offsetof(DjiMotorFeedback, current));
    static_assert(sizeof  (Friction::Feedback) * Friction::kCount <= sizeof(inputs.friction_feedback), "too many friction slots");

    const auto& friction_fb = friction_.ReadAll();

    std::memcpy(inputs.friction_feedback, friction_fb, sizeof(friction_fb));

    // 拨弹盘快照与 PDO 电机反馈块同布局，整块复制
    static_assert(sizeof  (Feeder::Feedback) == sizeof(DjiMotorFeedback), "feeder slot layout mismatch");
    static_assert(offsetof(Feeder::Feedback, status)  == offsetof(DjiMotorFeedback, status));
    static_assert(offsetof(Feeder::Feedback, omega)   == offsetof(DjiMotorFeedback, omega));
    static_assert(offsetof(Feeder::Feedback, current) == offsetof(DjiMotorFeedback, current));

    const auto& feeder_fb = feeder_.Read();

    std::memcpy(&inputs.feeder_feedback, &feeder_fb, sizeof(feeder_fb));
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
        last_sm2_count_ = sm2_count;

        if (operational) {
            last_command_ms_ = k_uptime_get_32();
        }
    }

    const bool alive = operational && (k_uptime_get_32() - last_command_ms_ < kCommandTimeoutMs);

    return alive && header.flags;
}

/**
 * @brief 1 ms 定时器回调，唤醒 EtherCAT 线程
 * @param timer 定时器实例
 */
static void OnTick(k_timer* timer)
{
    (void)timer;
    k_sem_give(&tick_sem_);
}

/**
 * @brief 任务单拍：组帧、交换 PDO、校验命令
 * @param context 未使用
 * @return Continue=正常
 */
static uint32_t last_sem_us_  = 0;
static uint32_t last_fill_us_ = 0;
static uint32_t last_poll_us_ = 0;
static uint32_t last_pub_us_  = 0;
static uint32_t min_sem_us_   = UINT32_MAX;
static uint32_t min_fill_us_  = UINT32_MAX;
static uint32_t min_poll_us_  = UINT32_MAX;
static uint32_t min_pub_us_   = UINT32_MAX;
static uint32_t max_sem_us_   = 0;
static uint32_t max_fill_us_  = 0;
static uint32_t max_poll_us_  = 0;
static uint32_t max_pub_us_   = 0;

static TaskResult Task(void* context)
{
    (void)context;

    const uint32_t imu_seq0 = imu_.ReadAll().seq;
    const uint32_t t0 = NowUs();
    k_sem_take(&tick_sem_, K_FOREVER);
    const uint32_t t1 = NowUs();
    last_sem_us_ = t1 - t0;
    if (last_sem_us_ < min_sem_us_) min_sem_us_ = last_sem_us_;
    if (last_sem_us_ > max_sem_us_) max_sem_us_ = last_sem_us_;

    static uint32_t prev_tick_ms = 0;
    static uint32_t prev_imu_seq = 0;
    const  uint32_t now_tick_ms  = k_uptime_get_32();
    if (prev_tick_ms != 0U && (now_tick_ms - prev_tick_ms) > 20U) {
        DUST_LOG_WRN("ecat stall dt=%ums (sem=%u fill=%u poll=%u pub=%u us, d_imu=%u)",
                     static_cast<unsigned>(now_tick_ms - prev_tick_ms),
                     static_cast<unsigned>(last_sem_us_),
                     static_cast<unsigned>(last_fill_us_),
                     static_cast<unsigned>(last_poll_us_),
                     static_cast<unsigned>(last_pub_us_),
                     static_cast<unsigned>(imu_seq0 - prev_imu_seq));
    }
    prev_tick_ms = now_tick_ms;
    prev_imu_seq = imu_seq0;

    PdoInputs  inputs  {};
    PdoOutputs outputs {};

    ReadTopics();
    FillInputs(inputs);

    // Poll 和 PDI 均可触发输入映射，先提交本拍的低频反馈。
    const unsigned int input_key = irq_lock();
    slave_.SetInputs(inputs);
    irq_unlock(input_key);
    const uint32_t t2 = NowUs();
    last_fill_us_ = t2 - t1;
    if (last_fill_us_ < min_fill_us_) min_fill_us_ = last_fill_us_;
    if (last_fill_us_ > max_fill_us_) max_fill_us_ = last_fill_us_;

    slave_.Poll();
    const uint32_t t3 = NowUs();
    last_poll_us_ = t3 - t2;
    if (last_poll_us_ < min_poll_us_) min_poll_us_ = last_poll_us_;
    if (last_poll_us_ > max_poll_us_) max_poll_us_ = last_poll_us_;

    // 链路状态取门面轮询缓存，不再自己读 MDIO
    const bool link_up = slave_.IsLinkUp(0);

    // PDO 缓冲与 PDI ISR 共用，仅在复制期间屏蔽中断。
    const unsigned int key = irq_lock();

    outputs = slave_.Outputs();

    const uint32_t sm2_count   = slave_.Sm2Count();
    const bool     operational = link_up && slave_.State() == AlState::Op;

    irq_unlock(key);

    boot_confirm_.FeedWatchdog();

    if (operational && boot_confirm_.IsTrial()) {
        if (boot_confirm_.ConfirmApp()) {
            DUST_LOG_INF("ecat: trial app confirmed");
        }
    }

    if (operational && outputs.header.magic == kCommandMagic && outputs.header.node_cmd == 1U) 
	{
        DUST_LOG_WRN("ecat: host requested reboot into bootloader");
        chassis_.Publish({});
        friction_.Publish({});
        feeder_.Publish(0);
        gimbal_.Publish({});
        k_msleep(20);
        // HPM5E00 未实现 sys_arch_reboot，直接触发 HPM_PPOR 软件复位回到 Bootloader
        ppor_reset_mask_set_source_enable(HPM_PPOR, ppor_reset_software);
        ppor_sw_reset(HPM_PPOR, 1000U);
        while (true) {
        }
    }

    const bool ctrl_allowed = DecodeCommand(outputs, sm2_count, operational);

    if (ctrl_allowed)
    {
		// 云台按每槽 cmd 处理：None 不发 / Normal 力矩 / Enable·Disable 命令帧
        chassis_.Publish(outputs.chassis_command.current);
        friction_.Publish(outputs.friction_command.current);
        feeder_.Publish(outputs.feeder_command.current);
        gimbal_.Publish(outputs.gimbal_command);
    }
    else
    {
        chassis_.Publish({});
        friction_.Publish({});
        feeder_.Publish(0);
        gimbal_.Publish({});
    }

    k_mutex_lock(&pdo_mutex_, K_FOREVER);
    outputs_ = outputs;
    k_mutex_unlock(&pdo_mutex_);

    const uint32_t t4 = NowUs();
    last_pub_us_ = t4 - t3;
    if (last_pub_us_ < min_pub_us_) min_pub_us_ = last_pub_us_;
    if (last_pub_us_ > max_pub_us_) max_pub_us_ = last_pub_us_;

    // 积压时丢弃旧节拍，等待下一拍，防止连续补跑饿死其他线程。
    if (k_sem_count_get(&tick_sem_) > 0) {
        k_sem_reset(&tick_sem_);
    }

    return TaskResult::Continue;
}

/**
 * @brief 初始化 ESC 与 Port0 的 RTL8201F
 * @return true=成功
 */
static bool thread_init()
{
    static ::ecat::EcatEscHpm esc_  {};
    static ::PhyRtl8201f      phy0_ {};

    // 按真实 ESC 端口排列；MDIO 地址由本项目 overlay 的 <1> 提供。
    static ::EcatPhy* const phys[] { &phy0_, nullptr };

    if (!boot_confirm_.Init()) {
        DUST_LOG_ERR("ecat: boot_confirm init failed");
        return false;
    }

    if (!slave_.Init(&esc_, phys, UpdateInputs)) {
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
    k_sem_init(&tick_sem_, 0, 1);
    k_timer_init(&tick_timer_, OnTick, nullptr);
    k_timer_start(&tick_timer_, K_MSEC(1), K_MSEC(1));

    thread_.Start(Task, K_NO_WAIT, ThreadPrio::High, nullptr, "ecat");

    return true;
}

REGISTER_INIT(thread_init, LateInit, High, HaltOnFail, nullptr, "ecat_init");
REGISTER_THREAD(thread_start, LateThread, ContinueOnFail, "ecat_start");

/**
 * @brief shell 命令 `dbg`：打印各设备在线与数据更新状态
 */
static void CmdDbg(uint8_t* args)
{
    (void)args;

    topic::remote_to::Message remote {};
    (void)zbus_chan_read(&pub_remote_to, &remote, K_NO_WAIT);
    RemoteFeedback rfb {};
    rfb.Fill(remote);

    Snapshot imu_snap {};
    imu_.ReadSnapshot(imu_snap);

    const auto& ch_fb = chassis_.ReadAll();
    const auto& fr_fb = friction_.ReadAll();
    const auto& fd_fb    = feeder_.Read();
    const auto& gb_fb = gimbal_.ReadAll();

    PdoOutputs out {};
    GetOutputs(out);
    const uint32_t ecat_age = k_uptime_get_32() - last_command_ms_;

    DUST_LOG_RAW("=== DEVICE FEEDBACK ===");
    DUST_LOG_RAW("ecat_us  : min=(%u,%u,%u,%u) last=(%u,%u,%u,%u) max=(%u,%u,%u,%u)",
                 static_cast<unsigned>(min_sem_us_),
                 static_cast<unsigned>(min_fill_us_),
                 static_cast<unsigned>(min_poll_us_),
                 static_cast<unsigned>(min_pub_us_),
                 static_cast<unsigned>(last_sem_us_),
                 static_cast<unsigned>(last_fill_us_),
                 static_cast<unsigned>(last_poll_us_),
                 static_cast<unsigned>(last_pub_us_),
                 static_cast<unsigned>(max_sem_us_),
                 static_cast<unsigned>(max_fill_us_),
                 static_cast<unsigned>(max_poll_us_),
                 static_cast<unsigned>(max_pub_us_));
    DUST_LOG_RAW("imu_us   : last=%u max=%u",
                 static_cast<unsigned>(imu_.LastReadUs()),
                 static_cast<unsigned>(imu_.MaxReadUs()));
    DUST_LOG_RAW("remote   : seq=%u cx=%.2f cy=%.2f yaw=%.2f pit=%.2f ctl=0x%x",
                 static_cast<unsigned>(rfb.source_seq),
                 static_cast<double>(rfb.axis[0]),
                 static_cast<double>(rfb.axis[1]),
                 static_cast<double>(rfb.axis[2]),
                 static_cast<double>(rfb.axis[3]),
                 static_cast<unsigned>(rfb.controls));
    DUST_LOG_RAW("imu      : seq=%u gyro=(%.2f,%.2f,%.2f) acc=(%.2f,%.2f,%.2f)",
                 static_cast<unsigned>(imu_snap.seq),
                 static_cast<double>(imu_snap.gyro[0]),
                 static_cast<double>(imu_snap.gyro[1]),
                 static_cast<double>(imu_snap.gyro[2]),
                 static_cast<double>(imu_snap.accel[0]),
                 static_cast<double>(imu_snap.accel[1]),
                 static_cast<double>(imu_snap.accel[2]));
    DUST_LOG_RAW("ecat     : link=%u al=0x%02x sm2=%u flags=%u age=%ums",
                 static_cast<unsigned>(slave_.IsLinkUp(0)),
                 static_cast<unsigned>(slave_.State()),
                 static_cast<unsigned>(last_sm2_count_),
                 static_cast<unsigned>(out.header.flags),
                 static_cast<unsigned>(ecat_age));
    for (uint8_t i = 0; i < Chassis::kCount; ++i) {
        DUST_LOG_RAW("chassis[%u]: st=%u omg=%.2f cur=%.2f cmd=%d",
                     static_cast<unsigned>(i),
                     static_cast<unsigned>(ch_fb[i].status),
                     static_cast<double>(ch_fb[i].omega),
                     static_cast<double>(ch_fb[i].current),
                     static_cast<int>(out.chassis_command.current[i]));
    }
    for (uint8_t i = 0; i < Friction::kCount; ++i) {
        DUST_LOG_RAW("frict[%u]  : st=%u omg=%.2f cur=%.2f cmd=%d",
                     static_cast<unsigned>(i),
                     static_cast<unsigned>(fr_fb[i].status),
                     static_cast<double>(fr_fb[i].omega),
                     static_cast<double>(fr_fb[i].current),
                     static_cast<int>(out.friction_command.current[i]));
    }
    DUST_LOG_RAW("feeder   : st=%u omg=%.2f cur=%.2f cmd=%d",
                 static_cast<unsigned>(fd_fb.status),
                 static_cast<double>(fd_fb.omega),
                 static_cast<double>(fd_fb.current),
                 static_cast<int>(out.feeder_command.current));
    for (uint8_t i = 0; i < Gimbal::kCount; ++i) {
        DUST_LOG_RAW("gimbal[%u] : st=%u pos=%.2f omg=%.2f tor=%.2f cmd=(%.2f,c=%u)",
                     static_cast<unsigned>(i),
                     static_cast<unsigned>(gb_fb[i].status),
                     static_cast<double>(gb_fb[i].position),
                     static_cast<double>(gb_fb[i].omega),
                     static_cast<double>(gb_fb[i].torque),
                     static_cast<double>(out.gimbal_command.torque[i]),
                     static_cast<unsigned>(out.gimbal_command.cmd[i]));
    }
}

REGISTER_SHELL_CMD("dbg", "show device update status", CmdDbg);

} // namespace thread::ecat
