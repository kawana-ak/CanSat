import serial
import time
import os
import csv

# ==========================================
# ハードウェアPWM制御クラス (先ほどのものを流用)
# ==========================================
class HardwareSG90:
    def __init__(self, chip_num=0, channel=1):
        self.pwm_path = f"/sys/class/pwm/pwmchip{chip_num}/pwm{channel}"
        export_path = f"/sys/class/pwm/pwmchip{chip_num}/export"

        if not os.path.exists(self.pwm_path):
            with open(export_path, "w") as f:
                f.write(str(channel))
            time.sleep(0.1)

        with open(f"{self.pwm_path}/period", "w") as f:
            f.write("20000000") # 20ms
        with open(f"{self.pwm_path}/enable", "w") as f:
            f.write("1")

    def set_angle(self, angle):
        # 0〜180度の指定を、-90〜90度に変換して計算
        angle_shifted = angle - 90.0
        angle_shifted = max(-90, min(90, angle_shifted))
        duty_ns = int(500000 + (angle_shifted + 90) * (2400000 - 500000) / 180)
        with open(f"{self.pwm_path}/duty_cycle", "w") as f:
            f.write(str(duty_ns))

# ==========================================
# メイン処理
# ==========================================
# パラメータ設定
MIN_SERVO_ANGLE = 45.0
MAX_SERVO_ANGLE = 120.0
ANGLE_STEP = 0.15
SERVO_INTERVAL = 0.02 # 20ms

MIN_DIST_CM = 1.0
MAX_DIST_CM = 1000.0

def main():
    # サーボの初期化 (チップ0、チャンネル1 = GPIO 13)
    servo = HardwareSG90(chip_num=0, channel=1)
    
    servo_angle = MIN_SERVO_ANGLE
    servo_direction = 1
    servo.set_angle(servo_angle)
    last_servo_update = time.time()

    # UARTの初期化
    try:
        ser = serial.Serial('/dev/serial0', 230400, timeout=0.01)
    except Exception as e:
        print(f"UARTエラー: {e}")
        return

    # ログファイルの作成
    log_filename = f"lidar_log_{int(time.time())}.csv"
    
    print(f"起動中... ログファイル: {log_filename}")
    time.sleep(2.0) # LiDAR安定待ち

    # LiDAR START 指令
    ser.write(b'\xA5\x60')

    raw_buf = bytearray()
    
    try:
        with open(log_filename, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
            # ヘッダー書き込み
            writer.writerow(['timestamp', 'servo_angle', 'lidar_angle', 'distance_cm'])
            
            print("ロギング開始。終了するには Ctrl+C を押してください。")
            
            while True:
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
                    
                    servo.set_angle(servo_angle)
                    last_servo_update = current_time

                # --- LiDAR UART 受信・解析 ---
                if ser.in_waiting > 0:
                    raw_buf.extend(ser.read(ser.in_waiting))
                
                # パケットパース
                while len(raw_buf) >= 10:
                    # ヘッダー (AA 55) を探す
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
                        break # データ未完
                        
                    # パケットの抽出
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
                        dist_mm = (pkt[off+1] >> 2) | (pkt[off+2] << 6)
                        
                        if dist_mm > 0:
                            dist_cm = dist_mm / 10.0
                            if MIN_DIST_CM <= dist_cm <= MAX_DIST_CM:
                                lidar_angle = fsa + (step * i)
                                if lidar_angle >= 360.0:
                                    lidar_angle -= 360.0
                                    
                                # 正方フィルター (正面90度範囲)
                                if lidar_angle <= 90.0 or lidar_angle >= 270.0:
                                    # ログに書き込み
                                    writer.writerow([
                                        f"{current_time:.3f}", 
                                        f"{servo_angle:.2f}", 
                                        f"{lidar_angle:.2f}", 
                                        f"{dist_cm:.1f}"
                                    ])

    except KeyboardInterrupt:
        print("\nロギング終了")
    finally:
        ser.close()

if __name__ == "__main__":
    main()
