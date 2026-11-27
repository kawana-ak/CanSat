import serial
import time
import math
import sys

# ==========================
# UART設定
# ==========================
PORT = "/dev/serial0"
BAUD = 230400

print("1. Connecting to serial port...", flush=True)
try:
    ser = serial.Serial(PORT, BAUD, timeout=1.0)
    print(f"   [SUCCESS] Connected to {PORT} at {BAUD} baud.", flush=True)
except Exception as e:
    print(f"   [ERROR] Failed to open port: {e}", flush=True)
    sys.exit(1)

# モーター回転用の初期設定
ser.dtr = False  
ser.rts = True

# LiDAR開始コマンド送信
print("2. Sending start command (0xA5 0x60)...", flush=True)
ser.write(b'\xA5\x60')
time.sleep(0.5) 

print("3. Waiting for one full rotation (360 degrees)...", flush=True)
print("-" * 60, flush=True)

raw_buffer = bytearray()
one_round_points = []  # 1回転分のデータを溜めるリスト
recording = False      # 計測開始フラグ
last_angle = None      # 角度跨ぎ監視用
break_outer = False

try:
    while True:
        data = ser.read(512)
        if data:
            raw_buffer.extend(data)
        else:
            continue

        if len(raw_buffer) > 8000:
            raw_buffer = raw_buffer[-4000:]

        while len(raw_buffer) >= 10:
            idx = raw_buffer.find(b'\xAA\x55')
            if idx == -1:
                raw_buffer = bytearray()
                break

            raw_buffer = raw_buffer[idx:]
            if len(raw_buffer) < 10:
                break

            packet_type = raw_buffer[2]  # 0x01:一回転の開始パケット, 0x00:通常の点群パケット
            record_count = raw_buffer[3]
            packet_len = 10 + record_count * 3

            if len(raw_buffer) < packet_len:
                break

            packet = raw_buffer[:packet_len]

            # 【1回転の境界線判定】
            # パケットタイプが 0x01（一回転の始まり）、または角度が360度から0度付近に巻き戻った場合
            is_new_scan = (packet_type == 0x01)

            if record_count >= 2:
                fsa = (((packet[4] >> 1) + (packet[5] << 7)) / 64.0)
                lsa = (((packet[6] >> 1) + (packet[7] << 7)) / 64.0)
                diff = (lsa - fsa + 360) % 360
                step = diff / (record_count - 1)

                # 念のため角度ベースでも一回転の境界を監視（ハイブリッド判定）
                if last_angle is not None and fsa < last_angle and (last_angle - fsa) > 180:
                    is_new_scan = True
                last_angle = fsa

                if is_new_scan:
                    if not recording:
                        # 最初の「1回転の始まり」を見つけたら記録を開始
                        print("[INFO] Start of rotation detected. Recording points...", flush=True)
                        recording = True
                    else:
                        # 記録中に次の「1回転の始まり」に達したら、1周分が完了したためループを抜ける
                        print("[INFO] End of rotation detected. Data collection complete.", flush=True)
                        break_outer = True
                        break

                # 記録モード中のみデータをリストに追加
                if recording:
                    for i in range(record_count):
                        off = 10 + i * 3
                        dist = ((packet[off + 1] >> 2) | (packet[off + 2] << 6))

                        if dist > 0:
                            angle = (fsa + step * i) % 360
                            rad = math.radians(angle)
                            x = dist * math.cos(rad)
                            y = dist * math.sin(rad)

                            one_round_points.append({
                                'angle': angle,
                                'dist': dist,
                                'x': x,
                                'y': y
                            })

            raw_buffer = raw_buffer[packet_len:]
        
        if break_outer:
            break

    # ==========================================
    # 取得した1回転分のデータをコンソールに表示
    # ==========================================
    print("\n" + "="*50)
    print(f"【結果】1回転分データ取得完了 (合計: {len(one_round_points)} 点)")
    print("="*50)
    
    # 見やすいようにデータを角度順（0度〜360度）に並び替えて出力します
    one_round_points.sort(key=lambda p: p['angle'])
    
    for idx, pt in enumerate(one_round_points):
        print(f"No.{idx:03d} -> 角度: {pt['angle']:6.1f}°, 距離: {pt['dist']:4d}mm, X: {pt['x']:7.1f}, Y: {pt['y']:7.1f}")

except KeyboardInterrupt:
    print("\n[INFO] Interrupted by user.", flush=True)

finally:
    # 終了時は自動でLiDARに停止命令を送り、モーターを止めます
    print("\n4. Sending STOP command to LiDAR...", flush=True)
    try:
        ser.write(b'\xA5\x65')  # 停止コマンド
        time.sleep(0.2)
        ser.dtr = True
        ser.rts = False
        time.sleep(0.2)
        ser.reset_input_buffer()
    except Exception as e:
        print(f"   [Warning] Failed to send stop command: {e}", flush=True)
    
    ser.close()
    print("[SUCCESS] Serial port closed. LiDAR safely stopped.", flush=True)
