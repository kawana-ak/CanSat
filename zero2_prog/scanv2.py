import serial
import time
import csv
import pigpio

# ==========================================
# パラメータ設定
# ==========================================
MIN_SERVO_ANGLE = 45.0
MAX_SERVO_ANGLE = 120.0
ANGLE_STEP = 0.15
SERVO_INTERVAL = 0.02 # 20ms

MIN_DIST_CM = 1.0
MAX_DIST_CM = 1000.0

def angle_to_duty(angle):
    # 45度〜120度の範囲制限
    angle_clamped = max(MIN_SERVO_ANGLE, min(MAX_SERVO_ANGLE, angle))
    # サーボのパルス幅 (0.5ms〜2.4ms をマイクロ秒で計算)
    pulse_us = 500.0 + (angle_clamped / 180.0) * (2400.0 - 500.0)
    # 50Hz (周期20000us) に対する pigpio のデューティ比 (0〜1,000,000)
    duty = int((pulse_us / 20000.0) * 1000000.0)
    return max(0, min(1000000, duty))

def main():
    # pigpioの初期化
    pi = pigpio.pi()
    if not pi.connected:
        print("エラー: pigpiodデーモンに接続できません。")
        return

    # GPIO 13 (PWM1) でハードウェアPWMを開始 (50Hz)
    servo_angle = MIN_SERVO_ANGLE
    servo_direction = 1
    pi.hardware_PWM(13, 50, angle_to_duty(servo_angle))
    last_servo_update = time.time()

    # UARTの初期化 (LiDAR用)
    try:
        ser = serial.Serial('/dev/serial0', 230400, timeout=0.01)
    except Exception as e:
        print(f"UARTエラー: {e}")
        pi.hardware_PWM(13, 0, 0)
        pi.stop()
        return

    log_filename = f"lidar_log_{int(time.time())}.csv"
    print(f"起動中... ログファイル: {log_filename}")
    time.sleep(2.0)

    # LiDAR START 指令
    ser.write(b'\xA5\x60')
    raw_buf = bytearray()
    
    try:
        with open(log_filename, 'w', newline='') as csvfile:
            writer = csv.writer(csvfile)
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
                        dist_mm = (pkt[off+1] >> 2) | (pkt[off+2] << 6)
                        
                        if dist_mm > 0:
                            dist_cm = dist_mm / 10.0
                            if MIN_DIST_CM <= dist_cm <= MAX_DIST_CM:
                                lidar_angle = fsa + (step * i)
                                if lidar_angle >= 360.0:
                                    lidar_angle -= 360.0
                                    
                                if lidar_angle <= 90.0 or lidar_angle >= 270.0:
                                    writer.writerow([
                                        f"{current_time:.3f}", 
                                        f"{servo_angle:.2f}", 
                                        f"{lidar_angle:.2f}", 
                                        f"{dist_cm:.1f}"
                                    ])

    except KeyboardInterrupt:
        print("\nロギング終了")
    finally:
        pi.hardware_PWM(13, 0, 0)
        pi.stop()
        ser.close()

if __name__ == "__main__":
    main()
