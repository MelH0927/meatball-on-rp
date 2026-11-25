"""貢丸主程式（Pi 端）。

    cd pi
    python3 -m ballbot.main              # 正常執行
    python3 -m ballbot.main --dry-run    # 不開 UART，只印出三輪目標速度（測 IMU / 遙控 / 混輪方向）
    python3 -m ballbot.main --log run.csv
    sudo python3 -m ballbot.main --rt    # 用即時排程降低 jitter（需要 root）
"""
import argparse
import csv
import os
import time

from . import config as C
from .controller import BalanceController
from .imu import make_imu
from .remote import make_remote
from .wheel_link import WheelLink

WHEEL_NAMES = {0: "左", 1: "右", 2: "後"}


def try_realtime():
    try:
        os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(50))
        print("已切換到 SCHED_FIFO 即時排程")
    except (PermissionError, AttributeError) as e:
        print(f"無法切換即時排程（{e}），用一般排程繼續")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true", help="不連 STM32，只印 setpoint")
    ap.add_argument("--log", help="把每個 tick 存成 CSV")
    ap.add_argument("--rt", action="store_true", help="SCHED_FIFO 即時排程（需 sudo）")
    args = ap.parse_args()

    if args.rt:
        try_realtime()

    imu = make_imu()
    remote = make_remote()
    ctrl = BalanceController()

    links = {}
    if not args.dry_run:
        for wid, port in C.WHEEL_PORTS.items():
            links[wid] = WheelLink(wid, port, C.BAUD)
            links[wid].send_gains(C.WHEEL_KP, C.WHEEL_KI, C.WHEEL_KD)

    log_f = log_w = None
    if args.log:
        log_f = open(args.log, "w", newline="")
        log_w = csv.writer(log_f)
        log_w.writerow(["t", "loop_dt_ms", "pitch", "roll", "enable", "sp_x", "sp_y", "vel_x", "vel_y",
                        "sp0", "sp1", "sp2", "vel0", "vel1", "vel2", "pwm0", "pwm1", "pwm2"])

    period = C.LOOP_PERIOD_S
    t0 = time.monotonic()
    next_tick = time.perf_counter()
    last_tick = None
    tick = 0
    overruns = 0
    max_dt = 0.0
    warned = ""

    try:
        while True:
            # ---- 固定 10 ms 節拍（James: if (currentMillis - previousMillis >= 10)） ----
            next_tick += period
            sleep = next_tick - time.perf_counter()
            if sleep > 0:
                time.sleep(sleep)
            else:
                overruns += 1
                if sleep < -period:          # 落後超過一整個週期就重新對齊，不要連續補跑
                    next_tick = time.perf_counter()
            now_pc = time.perf_counter()
            loop_dt = 0.0 if last_tick is None else now_pc - last_tick
            last_tick = now_pc
            max_dt = max(max_dt, loop_dt)
            now = time.monotonic()

            rs = remote.read()
            if rs.quit:
                break

            out = ctrl.step(imu.read(), rs)

            # ---- 安全檢查（原版沒有） ----
            for link in links.values():
                link.poll(now)
            reason = ""
            if ctrl.motor_enable:
                stale = [w for w, l in links.items() if l.is_stale(now, C.STATUS_TIMEOUT_S)]
                if stale:
                    reason = f"輪子 {stale} 沒回應"
                elif C.MAX_TILT_DEG is not None and max(abs(out.pitch), abs(out.roll)) > C.MAX_TILT_DEG:
                    reason = f"傾角超過 {C.MAX_TILT_DEG}°"
            if reason:
                ctrl.force_disable()
                if reason != warned:
                    print(f"\r⚠️  停止馬達：{reason}（按 enable 重新啟動）")
                warned = reason
            elif ctrl.motor_enable:
                warned = ""
            enable = bool(ctrl.motor_enable)

            # ---- 送給三顆 STM32 ----
            for wid, link in links.items():
                link.send_cmd(out.setpoints[wid], enable)

            # ---- log / 顯示 ----
            st = [links[w].status if w in links else None for w in range(3)]
            vel = [s.vel if s else "" for s in st]
            pwm = [s.pwm if s else "" for s in st]
            if log_w:
                log_w.writerow([f"{now - t0:.4f}", f"{loop_dt * 1000:.2f}", f"{out.pitch:.3f}", f"{out.roll:.3f}",
                                int(enable), f"{out.sp_x:.3f}", f"{out.sp_y:.3f}", out.vel_x, out.vel_y,
                                *(f"{s:.2f}" for s in out.setpoints), *vel, *pwm])
            tick += 1
            if tick % C.PRINT_EVERY_N_TICKS == 0:
                sps = " ".join(f"{WHEEL_NAMES[i]}{out.setpoints[i]:+6.1f}" for i in range(3))
                vs = " ".join(f"{v!s:>4}" for v in vel)
                print(f"\r{'EN ' if enable else 'off'} pitch{out.pitch:+6.1f} roll{out.roll:+6.1f} | "
                      f"sp {sps} | vel {vs} | trim {rs.trim1_deg:+.1f}/{rs.trim2_deg:+.1f} | "
                      f"maxdt {max_dt * 1000:4.1f}ms overrun {overruns}", end="", flush=True)
                max_dt = 0.0
    except KeyboardInterrupt:
        pass
    finally:
        print("\n關閉中…")
        for link in links.values():
            link.close()
        remote.close()
        if log_f:
            log_f.close()


if __name__ == "__main__":
    main()
