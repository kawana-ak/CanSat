import serial
import time
import os
import csv
import signal
import argparse
import pigpio

# ==========================================
# パラメータ設定
# ==========================================
MIN_SERVO_ANGLE = 0.0
MAX_SERVO_ANGLE = 75.0
ANGLE_STEP = 0.15
SERVO_INTERVAL = 0.02  # 20ms

MIN_DIST_CM = 1.0
MAX_DIST_CM = 1000.0

# YDLIDAR系コマンド
LIDAR_START_CMD = b'\xA5\x60'
LIDAR_STOP_CMD = b'\xA5\x65'

DEFAULT_LIDAR_ANGLE_OFFSET_DEG = 0.0


def angle_to_duty(angle):
    # 角度（15〜90度）をパルス幅（マイクロ秒）に変換
    angle_clamped = max(0.0, min(180.0, angle))
    pulse_us = 500.0 + (angle_clamped / 180.0) * (2400.0 - 500.0)
    # pigpioの hardware_PWM 用デューティ比 (0〜1,000,000)
    # 50Hz (20000μs周期) に対する割合
    duty = int((pulse_us / 20000.0) * 1000000.0)
    return max(0, min(1000000, duty))


def stop_lidar(ser):
    """UARTが使える限り、LiDAR停止指令を送ってからポートを閉じる。"""
    if ser is None:
        return

    try:
        if ser.is_open:
            ser.write(LIDAR_STOP_CMD)
            ser.flush()
            time.sleep(0.1)
            print("LiDAR STOP指令 (A5 65) を送信しました。")
    except Exception as e:
        print(f"LiDAR停止指令の送信に失敗しました: {e}")
    finally:
        try:
            if ser.is_open:
                ser.close()
        except Exception as e:
            print(f"UARTクローズ時エラー: {e}")


def main(
    waitTime=30.0,
    lidar_angle_offset=DEFAULT_LIDAR_ANGLE_OFFSET_DEG,
    log_filename=None,
):
    # pigpioデーモンの初期化
    pi = pigpio.pi()
    if not pi.connected:
        print("エラー: pigpiodデーモンに接続できません。")
        return False, None

    servo_angle = MIN_SERVO_ANGLE
    servo_direction = 1
    
    # GPIO 13 (PWM1) でハードウェアPWMを開始 (50Hz)
    pi.hardware_PWM(13, 50, angle_to_duty(servo_angle))
    last_servo_update = time.time()

    ser = None
    scan_success = False

    try:
        # UARTの初期化 (LiDAR用)
        ser = serial.Serial('/dev/serial0', 230400, timeout=0.01)

        if log_filename is None:
            log_filename = f"lidar_log_{int(time.time())}.csv"

        log_dir = os.path.dirname(os.path.abspath(log_filename))
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)

        print(f"起動中... ログファイル: {log_filename}")
        print(f"LiDAR角度オフセット: {lidar_angle_offset:+.2f} deg")
        time.sleep(2.0)  # LiDAR安定待ち

        # LiDAR START 指令
        ser.write(LIDAR_START_CMD)
        ser.flush()

        raw_buf = bytearray()
        startTime = time.monotonic()

        with open(log_filename, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            writer.writerow(['timestamp', 'servo_angle', 'lidar_angle', 'distance_cm'])

            print("ロギング開始。終了するには Ctrl+C を押してください。")

            while True:
                nowTime = time.monotonic()
                if nowTime - startTime >= waitTime:
                    print("指定時間が経過したためロギングを終了します。")
                    break

                # --- サーボ駆動制御 ---
                current_time = time.time()
                if current_time - last_servo_update >= SERVO_INTERVAL:
                    servo_angle += servo_direction * ANGLE_STEP
                    if servo_angle >= MAX_SERVO_ANGLE:
                        servo_angle = MAX_SERVO_ANGLE
                        servo_direction = -1
                    elif servo_angle <= MIN_SERVO_ANGLE:
                        servo_angle = MIN_SERVO_ANGLE
                        servo_direction = 1

                    pi.hardware_PWM(13, 50, angle_to_duty(servo_angle))
                    last_servo_update = current_time

                # --- LiDAR UART 受信・解析 ---
                if ser.in_waiting > 0:
                    raw_buf.extend(ser.read(ser.in_waiting))

                while len(raw_buf) >= 10:
                    header_idx = raw_buf.find(b'\xaa\x55')
                    if header_idx == -1:
                        raw_buf.clear()
                        break

                    if header_idx > 0:
                        del raw_buf[:header_idx]

                    if len(raw_buf) < 10:
                        break

                    record_count = raw_buf[3]
                    packet_len = 10 + record_count * 3

                    if len(raw_buf) < packet_len:
                        break

                    pkt = raw_buf[:packet_len]
                    del raw_buf[:packet_len]

                    if record_count < 2:
                        continue

                    fsa = ((pkt[4] >> 1) | (pkt[5] << 7)) / 64.0
                    lsa = ((pkt[6] >> 1) | (pkt[7] << 7)) / 64.0
                    diff = lsa - fsa
                    if diff < 0:
                        diff += 360.0
                    step = diff / (record_count - 1)

                    for i in range(record_count):
                        off = 10 + i * 3
                        dist_mm = (pkt[off + 1] >> 2) | (pkt[off + 2] << 6)

                        if dist_mm > 0:
                            dist_cm = dist_mm / 10.0
                            if MIN_DIST_CM <= dist_cm <= MAX_DIST_CM:
                                raw_lidar_angle = (fsa + (step * i)) % 360.0
                                lidar_angle = (raw_lidar_angle + lidar_angle_offset) % 360.0

                                if lidar_angle <= 90.0 or lidar_angle >= 270.0:
                                    writer.writerow([
                                        f"{current_time:.3f}",
                                        f"{servo_angle:.2f}",
                                        f"{lidar_angle:.2f}",
                                        f"{dist_cm:.1f}"
                                    ])

        scan_success = True

    except KeyboardInterrupt:
        print("\nCtrl+C / 終了シグナルを受けたためロギングを終了します。")
    except Exception as e:
        print(f"実行中エラー: {e}")
    finally:
        stop_lidar(ser)
        try:
            # サーボPWM停止
            pi.hardware_PWM(13, 0, 0)
            pi.stop()
        except:
            pass

    return scan_success, log_filename


def handle_exit_signal(signum, frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, handle_exit_signal)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, handle_exit_signal)

    parser = argparse.ArgumentParser(description="Servo sweep + YDLIDAR timed logger")
    parser.add_argument(
        '--wait',
        type=float,
        default=60.0,
        help='ロギング時間 [s] (default: 60)'
    )
    parser.add_argument(
        '--lidar-offset',
        type=float,
        default=DEFAULT_LIDAR_ANGLE_OFFSET_DEG,
        help='LiDAR角度補正 [deg]'
    )
    args = parser.parse_args()

    main(waitTime=args.wait, lidar_angle_offset=args.lidar_offset)
