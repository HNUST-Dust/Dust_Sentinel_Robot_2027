# EtherCAT PDI 中断耗时与线程掉频优化规划

> 历史规划。文中的诊断通道和临时脚本已移除，最终配置和实测数据见[性能实测与收尾记录](EtherCAT性能实测与收尾记录-2026-12-12.md)。

2026-12-12 · Sentinel 331abbb 工作树（含未提交的计时代码）· zephyr_user 7a2653e 工作树

## 1. 判断与目标

PDI 回调耗时足以干扰 1 ms 节拍，值得优先查。现有数据还不能把整机掉频归因于 PDI，也没有证明存在无效中断。先用同一秒内的累计量拆开“每次处理慢”和“线程两次运行之间隔得久”，再决定优化位置。目标是降低 IMU 间隔抖动和 EtherCAT 应用反馈延迟，同时保持总线状态转换与 PDO 交换语义。

### 本次数据能说明什么

| 观测 | 解释 |
|---|---|
| 400 个 IRQ 窗口，平均 8.8 次、2308.7 µs | 按总时长除以总次数估算，单次约 **262 µs**。8.8 已经取整，需原始计数才能精算。284.8 µs 是各窗口最大值的均值，325 µs 是所见最大值。 |
| 2308.7 µs 与 4391.4 µs | 禁止据此报告 52.6% CPU 占用。前者跨两次清零，含等待和日志期间发生的回调。后者从 ReadTopics 前到互斥锁释放后，排除了等信号量、尾部日志和清积压。两轮采集也没有对齐。 |
| 8.8 次/窗口 | 假设主站每毫秒触发一次且窗口长 8.8 ms，约 9 次完全合理。这个例子对应约 26% 回调时间占比。实际主站周期与窗口长度仍待测。 |
| IMU 767.73 Hz 与 944.82 Hz | 前者来自 imu_raw_dt，后者来自 ecat_imu_age。662 次序号增长仅看到 399 个相邻间隔，净差 263。173 是不连续间隔数。不能据此判定传感器丢样。 |
| ecat 77.78 Hz | 这是反馈组帧速率。该轮每次组帧平均跨约 12.15 个 IMU 序号。400 个差值都大于 1，与总线丢帧无直接对应。累计 run 比 21720/61454 缺少同一稳态时间段的增量，推不出关日志 270 Hz。 |
| age 最小 −1349 µs | FillInputs 先写 mcu_tick_us，再读 IMU 快照。其间 Highest 线程可以更新快照。另取交接时间计算帧龄，保留原协议时间戳含义。 |
| 两处 poll_us 分别为 1731.2 和 949.5 µs | age 通道测到 t_set_inputs − t_task_begin，含填充、Poll 及交换。prof 通道只测 Poll。cmd、pub 段还含前面的调试日志调用。 |
| SYNC0、SYNC1、RESET 计数为零 | 仅限所测窗口、所列回调。不能排除其他外设、系统时钟、线程抢占或日志代价。 |

主机脚本 scripts/imu_timing_check.py 的四次 collect_channel 依次执行。SPI 的 read_us 也是墙钟耗时。要判断 SPI 传输本身是否变慢，需同步观察片选和时钟，或对照传输区间内的抢占记录。

## 2. 源码路径与约束

下列共享路径相对 E:/Zephyr/zephyr_user。第 4、5 节已写入工作树，性能仍待实测。

1. zephyr/drivers/ethercat/hal/hpm/ecat_hal_hpm.cpp 的 OnPdiIrq 仅转发。DispatchThunk 用周期计数包住 Dispatch，逐次向下取整到微秒。入口、退出和统计本身未全部计入。ConsumeIrqStats 在关中断区复制并清零。
2. midlayer/ethercat/core/ecat_device.cpp 的 OnEscEvent → OnPdi → ReadAlEvent → HandleAlEvents。Poll 也读取并处理 AL 事件。应用层 slave_.Poll() 还承担周期服务。保留它，尤其要覆盖尚无 PDI 的启动期。
3. HandlePdiEvents 在 SM2 路径读取通道寄存器，标记首帧、完成可能的 pending OP，再消费输出或确认区域。符合 SM 同步条件才提交输入。SM3 事件另有确认。启用输入时有 RxPDO 优先选 SM2，否则有 TxPDO 才选 SM3。不能假设每个 PDI 就是一个 SM2。
4. core/pdo/ecat_process_data.cpp 中 ConsumeOutputs 包含 ESC 读和回调，PublishInputs 包含回调和 ESC 写。HAL 访问还区分对齐与非对齐。常态 PDO 搬运、寄存器访问和业务拷贝各自耗时尚未知。
5. project/thread/ecat/trd_ecat.cpp 与 modules/imu/imu_raw.cpp 均用 1 ms 定时器和拍末清积压。任务跨过节拍时可能丢掉待处理唤醒。先保留这一机制，避免连续补跑改变负载。shell 调度和日志格式化的影响单独做对照。

不能直接把 OnPdiIrq 改成只给信号量。不同来源有各自的确认动作，未确认可能重入，二值唤醒会合并事件。应用线程已观测到毫秒级间隔，直接延后可能覆盖过程数据、延迟首帧或邮箱响应。也不能把带有其他事件的快照当作纯 PDO 跳过。

## 3. 实施顺序

1. **基线**。固定主站周期、PDO 长度、编译配置和运行状态。先在稳定 OP 下仅启用下方秒级汇总，再分别复现各逐帧通道。每组建议至少 30 个完整窗口。单通道日志系统切换通道后看不到汇总，需用调试器读取下方 last_window_，或分轮记录并明确标注。关日志时也可读该快照。不得拼接不同轮次的分子与分母。
2. **定位**。比较每秒 PDI 次数、SM2/SM3 处理增量和主站实际发帧数。SM 计数含 Poll 路径，仅作对照。若次数异常，在 OnPdi 已读取的 events 上统计零、纯 SM2、纯 SM3、两者同时和其他事件，避免额外读寄存器。若单次耗时主导，分别在 ISR 路径测 ReadAlEvent、ReadSyncManager、ConsumeOutputs、PublishInputs 和区域确认，按调用数归一化。只累计周期数，禁止 ISR 内打印，不能混进 Poll 样本。
3. **单变量优化**。先试第 5 节纯 PDO 分支。它仅省去无关判断，编译器可能已做相同优化。若搬运占主导，优先检查实际映射长度、地址对齐、驱动分块与回调拷贝；没有实测依据时不缓存 SM 地址、不改变访问宽度。若回调占比低且开日志才掉频，优先减少逐拍日志和查表，保留秒级汇总。
4. **验收**。对比相同条件下的窗口占比、单次均值与峰值、IMU 和反馈频率、任务超时次数。另用相同抽样设置复核 IMU dt 与反馈间隔 p95、最大值及主站收到的反馈序号。检查冷启动、PREOP/SDO、SAFEOP 首帧、OP、退出再进入和断链恢复，核对 WKC、AL 状态与 PDO 内容。性能改善须超过重复基线的自然波动，状态或数据回归即撤回第 5 节。1 ms 是配置目标，尚无达标证据。

## 4. 实现代码一 · 同窗口统计

在 Sentinel 的 project/thread/ecat/trd_ecat.cpp 中，将以下定义放到 Task 之前、NowUs 和现有静态对象之后。复用现有 HAL 统计。按单核、常规可屏蔽 IRQ 和当前 ReadSnapshot 仅锁内复制的实现设计。外层锁让时间、计数和清零边界接近一致，内部嵌套锁按原 key 恢复。首次调用丢弃启动累计。快照供暂停调试时查看，运行中读多个字段可能跨更新。

~~~cpp
struct TimingWindow
{
    uint32_t span_us;
    uint32_t feedback;
    uint32_t imu;
    uint32_t sm2;
    uint32_t sm3;
    uint32_t pdi_count;
    uint32_t pdi_us;
    uint32_t pdi_max_us;
    uint32_t over_1ms;
    uint32_t task_max_us;
};

static volatile TimingWindow last_window_ {};

static void ReportTiming(uint32_t task_us)
{
    static bool started = false;
    static uint32_t begin = 0, fb = 0, imu = 0, sm2 = 0, sm3 = 0;
    static uint32_t over = 0, peak = 0;

    if (esc_ptr_ == nullptr) {
        return;
    }
    if (task_us > 1000U) {
        ++over;
    }
    if (task_us > peak) {
        peak = task_us;
    }
    if (started && NowUs() - begin < 1000000U) {
        return;
    }

    instance::imu::Snapshot sample {};
    const unsigned int key = irq_lock();
    const uint32_t now = NowUs();
    const auto irq = esc_ptr_->ConsumeIrqStats();
    instance::imu::imu_.ReadSnapshot(sample);
    const uint32_t out_count = slave_.Sm2Count();
    const uint32_t in_count = slave_.Sm3Count();
    irq_unlock(key);

    const TimingWindow w {
        now - begin, feedback_seq_ - fb, sample.seq - imu,
        out_count - sm2, in_count - sm3,
        irq.pdi_cnt, irq.pdi_us, irq.pdi_max_us, over, peak
    };
    begin = now;
    fb = feedback_seq_;
    imu = sample.seq;
    sm2 = out_count;
    sm3 = in_count;
    over = 0;
    peak = 0;
    if (!started) {
        started = true;
        return;
    }

    last_window_.span_us = w.span_us;
    last_window_.feedback = w.feedback;
    last_window_.imu = w.imu;
    last_window_.sm2 = w.sm2;
    last_window_.sm3 = w.sm3;
    last_window_.pdi_count = w.pdi_count;
    last_window_.pdi_us = w.pdi_us;
    last_window_.pdi_max_us = w.pdi_max_us;
    last_window_.over_1ms = w.over_1ms;
    last_window_.task_max_us = w.task_max_us;

    DUST_LOG_DBG("ecat_win", "%u,%u,%u,%u,%u,%u,%u,%u,%u,%u",
                 w.span_us, w.feedback, w.imu, w.sm2, w.sm3,
                 w.pdi_count, w.pdi_us, w.pdi_max_us,
                 w.over_1ms, w.task_max_us);
}
~~~

Task 中保留 t_task_end 和 ecat_prof。把它后面的整个 if (esc_ptr_ != nullptr) 旧 ecat_irq 输出块替换为下行，拍末信号量处理原样保留。

~~~cpp
    ReportTiming(t_task_end - t_task_begin);
~~~

只能有一个 ConsumeIrqStats 消费者。此版以 ecat_win 取代 ecat_irq，原脚本最后一轮不再适用。用 shell 的 log on ecat_win 1 获取十列原始数据，顺序同 TimingWindow。若需旧通道对照，切回基线版本。此版不输出 SYNC 和 RESET 统计。

- 每秒频率为对应增量 × 1000000 / span_us。跨窗口先分别求和再相除。
- PDI 回调墙钟占比为 100 × Σpdi_us / Σspan_us。单次均值为 Σpdi_us / Σpdi_count，分母为零则标记无样本。嵌套抢占、取整和统计边界都会带来误差。
- over_1ms 只计任务主体超过 1000 µs 的次数，不含尾部打印和等待，也不等于实际丢拍数。状态切换、计数器重置与调试暂停跨越的窗口剔除。
- 若另外复核帧龄，将 Task 原 age_us 定义替换为下行，并把脚本相应列的语义标为“交接后观测帧龄”。仅统计有效快照。t_set_inputs 在解锁后取得，可能包含额外抢占时间，无法代表主站收帧时刻。

~~~cpp
    const int32_t age_us = static_cast<int32_t>(t_set_inputs - inputs.imu.sample_tick_us);
~~~

## 5. 实现代码二 · 纯 PDO 中断分支

共享树 midlayer/ethercat/core/ecat_device.cpp 中仅替换 EcatDevice::OnPdi。这里给出可单独回退的候选实现。当前 HandleAlEvents 对纯过程数据只会执行 HandlePdiEvents，因而允许直接调用。将来若增加无条件处理须重新审核。零事件和任何混合管理事件沿用完整路径，保留原处理顺序。一次回调只读一次 AL Event。

~~~cpp
void EcatDevice::OnPdi()
{
    diagnostics_.OnPdi();

    if (!ready_) {
        return;
    }

    const uint16_t events = esc_->ReadAlEvent();
    constexpr uint16_t pdo_mask =
        al_event::kProcessOutput | al_event::kProcessInput;

    if (events != 0U && (events & pdo_mask) == events) {
        HandlePdiEvents(events);
        return;
    }

    HandleAlEvents(events);
}
~~~

该改动不会减少合法 PDI 次数，也不减少整帧读写。若单次耗时仍约 262 µs，且分段结果指向 PDO 数据搬运，应撤回这个分支，按实测热点处理。当前证据不足以给出直接屏蔽中断、合并事件或把整套协议栈迁出 ISR 的可靠实现。

## 6. 采集与回放

代码已写入 Sentinel 的 trd_ecat.cpp 和共享树的 EcatDevice::OnPdi()。未编译或烧录。新通道首次完成窗口后才注册，建议进入稳定 OP 后再等两秒查询。脚本默认使用 COM8 和 921600，先查 log list，再选择已注册通道，结束时尝试恢复列表里显示的原选择与分频。

~~~powershell
python scripts/ecat_window_check.py --port COM8 --count 30 --output temp/ecat_win.log
python scripts/ecat_window_check.py --input temp/ecat_win.log
python scripts/ecat_window_check.py --port COM8 --channel ecat_irq --count 400 --timeout 10
~~~

输出文件以新建方式打开，保留通道确认后收到的原始串口行。离线回放使用全部有效记录。仅使用单一通道的文件，旧版 ecat_irq 与 ecat_prof 都有七列，裸数据无法区分。若要分析历史 ecat_irq 文件，回放时也要指定 --channel ecat_irq。秒级记录无窗口序号，统计只覆盖成功接收的窗口，无法判断中间缺失了几个窗口。

本次 COM8 可打开，未收到 shell 应答，尚无实机新窗口数据。合成记录只用于核对脚本计算。
