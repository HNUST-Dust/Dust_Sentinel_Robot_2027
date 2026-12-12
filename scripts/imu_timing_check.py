"""IMU 与 EtherCAT 采样/发送时序诊断脚本。

通过串口连接下位机 shell，依次采集:
1. `imu_raw_dt`   : IMU 采样线程周期、SPI 读取耗时、任务耗时、数据变化率
2. `ecat_imu_age` : EtherCAT 线程周期、IMU 帧龄 (mcu_tick_us - sample_tick_us)、source_seq 重复与间隔
3. `thread show`  : 线程调度统计

用法:
    python scripts/imu_timing_check.py --port COM8 --count 500
"""

import argparse
import re
import statistics
import time

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
# DUST_LOG_DBG("imu_raw_dt", "%u,%u,%u,%u,%u,%u", seq, tick_us, dt_us, read_us, task_us, changed)
RE_IMU_RAW = re.compile(r"(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)\s*$")
# DUST_LOG_DBG("ecat_imu_age", "%u,%u,%u,%u,%u,%d,%u,%u", fb_seq, mcu_us, ecat_dt_us, imu_seq, d_imu_seq, age_us, d_sample_us, poll_us)
RE_ECAT_AGE = re.compile(r"(\d+),(\d+),(\d+),(\d+),(\d+),(-?\d+),(\d+),(\d+)\s*$")
# DUST_LOG_DBG("ecat_prof", "%u,%u,%u,%u,%u,%u,%u", fill, poll, swap, cmd, pub, mtx, total)
RE_ECAT_PROF = re.compile(r"(\d+),(\d+),(\d+),(\d+),(\d+),(\d+),(\d+)\s*$")


def clean(raw: bytes) -> str:
    return ANSI.sub("", raw.decode("utf-8", errors="replace")).strip()


def percentile(sorted_vals, p: float) -> float:
    if not sorted_vals:
        return 0.0
    idx = int(round((len(sorted_vals) - 1) * p))
    return float(sorted_vals[max(0, min(idx, len(sorted_vals) - 1))])


def summarize(name: str, vals) -> str:
    if not vals:
        return f"{name}: (no data)"
    s = sorted(vals)
    return (
        f"{name:14s}: mean={statistics.mean(s):8.1f}  "
        f"p50={percentile(s, 0.50):8.1f}  "
        f"p95={percentile(s, 0.95):8.1f}  "
        f"min={s[0]:8.1f}  max={s[-1]:8.1f}"
    )


def send_cmd(ser, cmd: str, wait: float = 0.15) -> list[str]:
    ser.write((cmd + "\r\n").encode("ascii"))
    ser.flush()
    time.sleep(wait)
    lines = []
    while ser.in_waiting:
        line = clean(ser.readline())
        if line:
            lines.append(line)
    return lines


def collect_channel(ser, channel: str, pattern: re.Pattern, count: int, timeout: float, div: int = 1):
    ser.reset_input_buffer()
    send_cmd(ser, "log off", wait=0.1)
    ser.reset_input_buffer()
    ser.write(f"log on {channel} {div}\r\n".encode("ascii"))
    ser.flush()

    rows = []
    deadline = time.monotonic() + timeout
    while len(rows) < count and time.monotonic() < deadline:
        raw = ser.readline()
        if not raw:
            continue
        line = clean(raw)
        m = pattern.search(line)
        if m:
            rows.append([int(x) for x in m.groups()])

    send_cmd(ser, "log off", wait=0.1)
    return rows


def analyze_imu_raw(rows: list[list[int]], div: int) -> None:
    print(f"\n=== imu_raw_dt (samples={len(rows)}, div={div}) ===")
    if len(rows) < 2:
        print("样本不足，请检查固件是否已烧录日志代码")
        return

    seqs = [r[0] for r in rows]
    ticks = [r[1] for r in rows]
    dts = [r[2] for r in rows if r[2] > 0]
    reads = [r[3] for r in rows]
    tasks = [r[4] for r in rows]
    changed = [r[5] for r in rows]

    d_seqs = [seqs[i] - seqs[i - 1] for i in range(1, len(seqs))]
    skips = sum(1 for d in d_seqs if d != div)
    span_us = (ticks[-1] - ticks[0]) & 0xFFFFFFFF
    hz = ((seqs[-1] - seqs[0]) * 1e6 / span_us) if span_us > 0 else 0.0

    gyro_chg = sum(1 for c in changed if c & 0x01)
    accel_chg = sum(1 for c in changed if c & 0x02)
    any_chg = sum(1 for c in changed if c != 0)
    n = len(changed)

    print(f"有效采样率     : {hz:.2f} Hz (seq {seqs[0]} -> {seqs[-1]}, span={span_us/1000:.1f} ms, 跳号={skips})")
    print(summarize("dt_us", dts))
    print(summarize("read_us (SPI)", reads))
    print(summarize("task_us", tasks))
    print(f"传感器数据变化 : any={any_chg}/{n} ({100*any_chg/n:.1f}%), gyro={gyro_chg}/{n} ({100*gyro_chg/n:.1f}%), accel={accel_chg}/{n} ({100*accel_chg/n:.1f}%)")


def analyze_ecat_age(rows: list[list[int]], div: int) -> None:
    print(f"\n=== ecat_imu_age (samples={len(rows)}, div={div}) ===")
    if len(rows) < 2:
        print("样本不足，请检查固件是否已烧录日志代码")
        return

    fb_seqs = [r[0] for r in rows]
    mcu_ticks = [r[1] for r in rows]
    ecat_dts = [r[2] for r in rows if r[2] > 0]
    imu_seqs = [r[3] for r in rows]
    d_imu_seqs = [r[4] for r in rows]
    ages = [r[5] for r in rows]
    d_samples = [r[6] for r in rows if r[6] > 0]
    polls = [r[7] for r in rows]

    span_us = (mcu_ticks[-1] - mcu_ticks[0]) & 0xFFFFFFFF
    ecat_hz = ((fb_seqs[-1] - fb_seqs[0]) * 1e6 / span_us) if span_us > 0 else 0.0
    unique_imu = (imu_seqs[-1] - imu_seqs[0])
    imu_hz = (unique_imu * 1e6 / span_us) if span_us > 0 else 0.0

    zero_cnt = sum(1 for d in d_imu_seqs if d == 0)
    one_cnt = sum(1 for d in d_imu_seqs if d == 1)
    gt1_cnt = sum(1 for d in d_imu_seqs if d > 1)
    avg_repeat = len(rows) / unique_imu if unique_imu > 0 else 0.0

    print(f"ecat 周期频率  : {ecat_hz:.2f} Hz (fb_seq {fb_seqs[0]} -> {fb_seqs[-1]}, span={span_us/1000:.1f} ms)")
    print(f"IMU 更新频率   : {imu_hz:.2f} Hz (d_imu_seq={unique_imu}, 平均每帧重复={avg_repeat:.2f} 次)")
    print(f"d_imu_seq 分布 : 0(重复)={zero_cnt}, 1(正常)={one_cnt}, >1(跳帧)={gt1_cnt}")
    print(summarize("ecat_dt_us", ecat_dts))
    print(summarize("age_us", ages))
    print(summarize("d_sample_us", d_samples))
    print(summarize("poll_us", polls))


def analyze_ecat_prof(rows: list[list[int]], div: int) -> None:
    print(f"\n=== ecat_prof (samples={len(rows)}, div={div}) ===")
    if not rows:
        print("样本不足，请检查固件是否已烧录 ecat_prof 日志")
        return
    names = ["fill_us", "poll_us", "swap_us", "cmd_us", "pub_us", "mtx_us", "total_us"]
    for idx, name in enumerate(names):
        print(summarize(name, [r[idx] for r in rows]))


def analyze_ecat_irq(rows: list[list[int]], div: int) -> None:
    print(f"\n=== ecat_irq (samples={len(rows)}, div={div}) ===")
    if not rows:
        print("样本不足，请检查固件是否已烧录 ecat_irq 日志")
        return
    names = ["pdi_cnt", "pdi_us", "pdi_max_us", "sync0_cnt", "sync0_us", "sync1_cnt", "reset_cnt"]
    for idx, name in enumerate(names):
        print(summarize(name, [r[idx] for r in rows]))


def main() -> None:
    p = argparse.ArgumentParser(description="IMU 与 EtherCAT 时序诊断")
    p.add_argument("--port", default="COM8")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--count", type=int, default=400, help="每个通道采集样本数")
    p.add_argument("--div", type=int, default=1, help="log on 分频")
    p.add_argument("--timeout", type=float, default=6.0, help="单通道采集超时 s")
    args = p.parse_args()

    import serial

    with serial.Serial(args.port, args.baud, timeout=0.2) as ser:
        time.sleep(0.1)
        send_cmd(ser, "log off", wait=0.1)

        print("=== thread show ===")
        for cmd in ("thread list", "thread show imu_raw", "thread show ecat"):
            for line in send_cmd(ser, cmd, wait=0.2):
                print(line)

        imu_rows = collect_channel(ser, "imu_raw_dt", RE_IMU_RAW, args.count, args.timeout, args.div)
        analyze_imu_raw(imu_rows, args.div)

        ecat_rows = collect_channel(ser, "ecat_imu_age", RE_ECAT_AGE, args.count, args.timeout, args.div)
        analyze_ecat_age(ecat_rows, args.div)

        prof_rows = collect_channel(ser, "ecat_prof", RE_ECAT_PROF, args.count, args.timeout, args.div)
        analyze_ecat_prof(prof_rows, args.div)

        irq_rows = collect_channel(ser, "ecat_irq", RE_ECAT_PROF, args.count, args.timeout, args.div)
        analyze_ecat_irq(irq_rows, args.div)


if __name__ == "__main__":
    main()
