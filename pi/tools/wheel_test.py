"""單輪 bring-up / 調參工具：Pi 直接對一顆 STM32 下指令，看它回報什麼。

    cd pi
    # 1) 開迴路：確認方向與編碼器正負（輪子要懸空！）
    python3 -m tools.wheel_test --id 0 --mode pwm --value 80
    # 2) 閉迴路：step response，存 CSV 畫圖
    python3 -m tools.wheel_test --id 0 --mode vel --value 20 --duration 2 --csv step.csv
    # 3) 試別組 PID
    python3 -m tools.wheel_test --id 0 --mode vel --value 20 --kp 4 --ki 1 --kd 0.05

不給 --port 時用 config.WHEEL_PORTS[id]。Ctrl-C 隨時停止。
"""
import argparse
import csv
import time

from ballbot import config as C
from ballbot.wheel_link import WheelLink


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--id", type=int, required=True, choices=[0, 1, 2])
    ap.add_argument("--port")
    ap.add_argument("--mode", choices=["pwm", "vel"], required=True,
                    help="pwm = 開迴路直接給 PWM；vel = 閉迴路目標轉速（counts/10ms）")
    ap.add_argument("--value", type=float, required=True)
    ap.add_argument("--duration", type=float, default=3.0, help="秒")
    ap.add_argument("--settle", type=float, default=0.5, help="開始前先送幾秒 0（記錄初始狀態）")
    ap.add_argument("--kp", type=float)
    ap.add_argument("--ki", type=float)
    ap.add_argument("--kd", type=float)
    ap.add_argument("--csv")
    args = ap.parse_args()

    link = WheelLink(args.id, args.port or C.WHEEL_PORTS[args.id], C.BAUD)
    kp = C.WHEEL_KP if args.kp is None else args.kp
    ki = C.WHEEL_KI if args.ki is None else args.ki
    kd = C.WHEEL_KD if args.kd is None else args.kd
    link.send_gains(kp, ki, kd)
    print(f"wheel {args.id} @ {link.port}  gains kp={kp} ki={ki} kd={kd}")

    rows = []
    open_loop = args.mode == "pwm"
    t0 = time.monotonic()
    next_t = time.perf_counter()
    try:
        while True:
            t = time.monotonic() - t0
            if t > args.settle + args.duration:
                break
            value = args.value if t >= args.settle else 0.0
            link.send_cmd(value, enable=True, open_loop=open_loop)
            for st in link.poll():
                rows.append((round(t, 4), value, st.vel, st.pwm, st.enc_pos, st.flags))
            if rows and len(rows) % 10 == 0:
                _, v, vel, pwm, pos, fl = rows[-1]
                print(f"\rt={t:5.2f}s  cmd={v:+7.1f}  vel={vel:+4d}  pwm={pwm:+4d}  pos={pos:+8d}  "
                      f"flags=0x{fl:02x}", end="", flush=True)
            next_t += 0.01
            time.sleep(max(0.0, next_t - time.perf_counter()))
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
        print()

    if not rows:
        print("❌ 完全沒收到 STATUS：檢查 TX/RX 是否交叉、GND 是否共地、baud、MOTOR_ID 是否等於 --id")
        return
    moving = [r for r in rows if r[0] >= args.settle + 0.5]
    if moving:
        avg_vel = sum(r[2] for r in moving) / len(moving)
        print(f"穩態平均 vel = {avg_vel:+.1f} counts/10ms（{len(rows)} 筆 STATUS，"
              f"送出 {link.sent} 包，CRC 錯 {link.parser.crc_errors}）")
        if open_loop and args.value > 0 and avg_vel < 0:
            print("⚠️  正 PWM 卻量到負轉速 → 把這顆的 ENCODER_INVERT 改成 1 再燒一次，否則閉迴路會暴衝")
    if args.csv:
        with open(args.csv, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "cmd", "vel", "pwm", "enc_pos", "flags"])
            w.writerows(rows)
        print(f"已存 {args.csv}")


if __name__ == "__main__":
    main()
