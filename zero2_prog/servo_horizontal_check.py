#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
servo_horizontal_check.py

Raspberry Pi Zero 2 W + MG90S の水平角を手動で確認するためのプログラム。

現在の 3dScanLidar_v2.py と同じ設定:
    pwmchip0 / pwm1 = GPIO13
    PWM period = 20 ms
    pulse width = 0.5 ms ～ 2.4 ms
    angle = 0 ～ 180 deg

使い方:
    sudo python3 servo_horizontal_check.py

操作:
    数値     : その角度へ移動   例) 92.5
    +10      : +10 deg
    +1       : +1 deg
    +0.1     : +0.1 deg
    -0.1     : -0.1 deg
    -1       : -1 deg
    -10      : -10 deg
    s        : 現在角を「水平」として保存
    q        : 終了

デフォルトでは、現在の3Dスキャンで使用している 45～120 deg の範囲だけ許可します。
必要なら --min-angle / --max-angle で変更できます。
"""

import argparse
import json
import os
import time
from pathlib import Path


class HardwareSG90:
    def __init__(self, chip_num=0, channel=1):
        self.pwm_path = f"/sys/class/pwm/pwmchip{chip_num}/pwm{channel}"
        export_path = f"/sys/class/pwm/pwmchip{chip_num}/export"

        if not os.path.exists(self.pwm_path):
            with open(export_path, "w") as f:
                f.write(str(channel))
            time.sleep(0.1)

        enable_path = f"{self.pwm_path}/enable"

        # 再実行時に period 設定で EBUSY にならないよう、一度停止する。
        try:
            with open(enable_path, "r") as f:
                enabled = f.read().strip() == "1"
        except Exception:
            enabled = False

        if enabled:
            with open(enable_path, "w") as f:
                f.write("0")

        with open(f"{self.pwm_path}/period", "w") as f:
            f.write("20000000")  # 20 ms = 50 Hz

        with open(enable_path, "w") as f:
            f.write("1")

    def set_angle(self, angle):
        angle = max(0.0, min(180.0, float(angle)))

        # 現在の3Dスキャンコードと同じパルス幅変換
        angle_shifted = angle - 90.0
        angle_shifted = max(-90.0, min(90.0, angle_shifted))

        duty_ns = int(
            500000
            + (angle_shifted + 90.0)
            * (2400000 - 500000)
            / 180.0
        )

        with open(f"{self.pwm_path}/duty_cycle", "w") as f:
            f.write(str(duty_ns))

    def disable(self):
        try:
            with open(f"{self.pwm_path}/enable", "w") as f:
                f.write("0")
        except Exception as e:
            print(f"PWM停止時エラー: {e}")


def clamp(value, min_value, max_value):
    return max(min_value, min(max_value, value))


def save_calibration(path, horizontal_angle):
    # これまで 90 deg を水平基準としていた場合の補正量
    servo_offset = horizontal_angle - 90.0

    data = {
        "horizontal_servo_angle_deg": round(horizontal_angle, 3),
        "reference_horizontal_angle_deg": 90.0,
        "servo_offset_deg": round(servo_offset, 3),
        "note": (
            "3D座標化では pitch_deg = servo_angle - "
            "horizontal_servo_angle_deg を使用する。"
        ),
    }

    path = Path(path)
    path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )

    return servo_offset


def print_help():
    print()
    print("操作:")
    print("  数値     : 指定角度へ移動  例: 92.5")
    print("  +10/+1/+0.1")
    print("  -0.1/-1/-10")
    print("  s        : 現在角を水平として保存")
    print("  h        : このヘルプ")
    print("  q        : 終了")
    print()


def main():
    parser = argparse.ArgumentParser(
        description="MG90S horizontal-angle calibration for CanSat 3D LiDAR"
    )
    parser.add_argument("--chip", type=int, default=0)
    parser.add_argument("--channel", type=int, default=1,
                        help="現在の構成では pwm1 = GPIO13")
    parser.add_argument("--start-angle", type=float, default=90.0)
    parser.add_argument("--min-angle", type=float, default=45.0)
    parser.add_argument("--max-angle", type=float, default=120.0)
    parser.add_argument(
        "--output",
        default="servo_horizontal_calibration.json",
        help="水平角の保存先",
    )
    args = parser.parse_args()

    if not (0.0 <= args.min_angle < args.max_angle <= 180.0):
        raise ValueError("--min-angle/--max-angle は 0～180 deg 内で指定してください")

    current_angle = clamp(
        args.start_angle,
        args.min_angle,
        args.max_angle,
    )

    servo = None

    try:
        print("=== LiDAR サーボ水平確認 ===")
        print(f"使用PWM: pwmchip{args.chip}/pwm{args.channel} (現構成では GPIO13)")
        print(f"安全可動範囲: {args.min_angle:.1f} ～ {args.max_angle:.1f} deg")
        print()
        print("LiDAR本体そのものではなく、")
        print("『LiDARのレーザ走査面が地面と平行』になる角度を探してください。")
        print("水準器・スマホの水平器・定規などを使うと確認しやすいです。")
        print()

        servo = HardwareSG90(args.chip, args.channel)
        servo.set_angle(current_angle)
        time.sleep(0.5)

        print(f"開始角度: {current_angle:.1f} deg")
        print_help()

        while True:
            try:
                command = input(
                    f"[現在 {current_angle:.1f} deg] > "
                ).strip().lower()
            except EOFError:
                break

            if not command:
                continue

            if command in ("q", "quit", "exit"):
                break

            if command in ("h", "help", "?"):
                print_help()
                continue

            if command in ("s", "save"):
                servo_offset = save_calibration(
                    args.output,
                    current_angle,
                )

                print()
                print("========================================")
                print(f"水平角を保存しました: {current_angle:.1f} deg")
                print(f"保存先: {args.output}")
                print(f"90 deg 基準からの補正量: {servo_offset:+.1f} deg")
                print()
                print("現在の 3dScanLidar_v2.py の走査範囲を")
                print("同じ量だけずらす場合:")
                print()
                print(
                    "  python3 3dScanLidar_v2.py "
                    f"--servo-offset {servo_offset:+.1f}"
                )
                print()
                print("3D点群への変換時の水平基準:")
                print()
                print(
                    "  --servo-zero-deg "
                    f"{current_angle:.1f}"
                )
                print("========================================")
                print()
                continue

            # +1, -0.1 などは増減、それ以外の数値は絶対角度。
            try:
                if command.startswith(("+", "-")):
                    requested = current_angle + float(command)
                else:
                    requested = float(command)
            except ValueError:
                print("入力を認識できません。h で操作一覧を表示します。")
                continue

            requested_clamped = clamp(
                requested,
                args.min_angle,
                args.max_angle,
            )

            if requested_clamped != requested:
                print(
                    f"安全範囲外のため {requested:.1f} deg -> "
                    f"{requested_clamped:.1f} deg に制限しました。"
                )

            current_angle = requested_clamped
            servo.set_angle(current_angle)
            time.sleep(0.15)

    except PermissionError:
        print()
        print("PWMへアクセスできません。sudo付きで実行してください:")
        print("  sudo python3 servo_horizontal_check.py")
        raise

    except KeyboardInterrupt:
        print("\nCtrl+Cで終了します。")

    finally:
        if servo is not None:
            servo.disable()
        print("PWMを停止しました。")


if __name__ == "__main__":
    main()

