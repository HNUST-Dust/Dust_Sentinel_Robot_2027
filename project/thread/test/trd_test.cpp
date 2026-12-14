/**
 * @file trd_test.cpp
 * @author qingyu
 * @brief 达妙电机测试：初始化 DM，每 1 s 发一帧使能，观察反馈
 * @version 0.2
 * @date 2026-12-09
 *
 * @copyright Copyright (c) 2026
 *
 */

#include <cstdint>
#include "dm.hpp"
#include "thread.hpp"
#include "Init_entry.hpp"
#include "to_can_tx.hpp"
#include "Irq_handlers.hpp"
#include "timer.hpp"
#include "log.hpp"

namespace thread::test {

static Thread<1024> thread_ {};

// 电机控制 ID 0x02、反馈 ID（Master ID）0x12，接 CAN0
static constexpr uint16_t kDmCanId    = 0x02;
static constexpr uint16_t kDmMasterId = 0x12;

static DmMotor dm_motor_ {};
static Timer   enable_timer_ {1000};
static uint32_t tx_version_ = 0;

/**
 * @brief 发一帧使能命令到 CAN0 发送队列
 */
static void SendEnable()
{
    if (dm_motor_.ReadAll().err == DmErrorStatus::Enable) {
        return;                                     // 已使能，不再重复下发
    }

    topic::to_can_tx::Message msg {};

    msg.tx_id   = kDmCanId;
    msg.version = ++tx_version_;

    dm_motor_.PackCmdFrame(msg.data, DmMotor::Cmd::Enable);

    const int           ret = k_msgq_put(&user_can0_msgq, &msg, K_NO_WAIT);
    const DmErrorStatus err = dm_motor_.ReadAll().err;

    DUST_LOG_INF("dm enable: err=%d ret=%d", static_cast<int>(err), ret);
}

/**
 * @brief 任务单拍：1 s 定时触发一帧使能
 * @param context 未使用
 * @return Continue
 */
static TaskResult Task(void* context)
{
    (void)context;

    enable_timer_.Update();
    enable_timer_.Clock(SendEnable);

    return TaskResult::Continue;
}

/**
 * @brief 初始化达妙电机对象
 * @return true=成功
 */
static bool thread_init()
{
    DmMotor::Config cfg {
        .ctrl_met      = ControlMethon::Mit,
        .can_id        = kDmCanId,
        .master_id     = kDmMasterId,
        .gearbox_ratio = 1.0f,
        .wheel_r       = 1.0f,
        .kp            = 0.0f,
        .kd            = 0.0f,
        .PMAX          = 12.5f,
        .VMAX          = 45.0f,
        .TMAX          = 10.0f,
    };

    dm_motor_.Init(cfg);

    DUST_LOG_INF("dm test ready: CAN0 id=0x%02x master=0x%02x, enable until enabled", kDmCanId, kDmMasterId);

    return true;
}

/**
 * @brief 启动测试线程
 * @return true=成功
 */
static bool thread_start()
{
    thread_.Start(Task, K_MSEC(1), ThreadPrio::Normal, nullptr, "test", ThreadFaultConfig{ nullptr, nullptr, ThreadFaultPolicy::Isolate });
    return true;
}

REGISTER_INIT(thread_init, MidInit, High, HaltOnFail, nullptr, "test_init");
REGISTER_THREAD(thread_start, MidThread, ContinueOnFail, "test_start");

} // namespace thread::test

// 反馈帧 ID = Master ID；每收到一帧打一条
CAN_RX_HANDLER(USER_RX_CAN0, 0x12, [](uint8_t* data) {
    thread::test::dm_motor_.CanCpltRxCallback(data);

    const DmMotor::Snapshot snap = thread::test::dm_motor_.ReadAll();

    DUST_LOG_INF("dm_fb err=%d rad=%.3f omg=%.3f tor=%.3f",
                 static_cast<int>(snap.err),
                 static_cast<double>(snap.radian),
                 static_cast<double>(snap.omega),
                 static_cast<double>(snap.torque));
});
