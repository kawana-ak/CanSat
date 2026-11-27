import serial
import time
import math

# --- UART設定 ---
# LiDAR用のポート (Raspberry Pi ZeroのGPIOハードウェアUART)
LIDAR_PORT = '/dev/serial0'  

# LiDAR用シリアルポートの初期化
uart_lidar = serial.Serial(port=LIDAR_PORT, baudrate=230400, timeout=0)

# --- 基本パラメータ ---
DIST_THRESHOLD = 10.0   # クラスタリングしきい値(cm)
MIN_POINTS = 6          # クラスタ最小点数
MAX_POINTS = 100.0      # クラスタ最大点数
MIN_RANGE = 15.0        # 距離フィルタ下限(cm)
MAX_RANGE = 100.0       # 距離フィルタ上限(cm)
SEND_INTERVAL_REVS = 2  # 2周ごとに計算

# --- 中央位置判定パラメータ ---
IDEAL_DIST = 60.0       # 四方の物体までの理想距離(cm)
DIST_TOLERANCE = 15.0   # 許容誤差(±cm)
REQUIRED_OBJECTS = 3    # 3方向以上で物体があれば中央とみなす

# --- LiDAR 初期化 ---
time.sleep(1.0)
uart_lidar.write(b'\xA5\x60') 
print("LiDAR Centering Mode: Looking for surroundings...")

raw_buffer = bytearray()
scan_data = [0] * 360
last_fsa = 0
rev_count = 0

while True:
    # データが受信バッファにあるか確認
    if uart_lidar.in_waiting > 0:
        raw_buffer.extend(uart_lidar.read(uart_lidar.in_waiting))
        if len(raw_buffer) > 4096: raw_buffer = raw_buffer[-2048:]
            
        while len(raw_buffer) >= 10:
            header_idx = raw_buffer.find(b'\xAA\x55')
            if header_idx == -1: raw_buffer = bytearray(); break
            if header_idx > 0: raw_buffer = raw_buffer[header_idx:]
            
            if len(raw_buffer) < 4: break
            record_count = raw_buffer[3]
            packet_len = 10 + record_count * 3
            if len(raw_buffer) < packet_len: break
            
            packet = raw_buffer[:packet_len]
            if record_count >= 2:
                fsa = ((packet[4] >> 1) + (packet[5] << 7)) / 64.0
                lsa = ((packet[6] >> 1) + (packet[7] << 7)) / 64.0
                
                if fsa < last_fsa:
                    rev_count += 1
                    if rev_count >= SEND_INTERVAL_REVS:
                        rev_count = 0
                        
                        # 1. クラスタリング実行
                        clusters, current_cluster = [], []
                        for a in range(360):
                            d = scan_data[a]
                            if d > 0:
                                if not current_cluster or abs(d - current_cluster[-1][1]) < DIST_THRESHOLD:
                                    current_cluster.append((a, d))
                                else:
                                    clusters.append(current_cluster); current_cluster = [(a, d)]
                            elif current_cluster:
                                clusters.append(current_cluster); current_cluster = []

                        # 2. クラスタをフィルタリングし、距離が近い順に整理
                        valid_clusters_info = [] # (平均距離, クラスタデータ) 
                        objects_at_ideal = 0
                        
                        for c in clusters:
                            if MIN_POINTS <= len(c) <= MAX_POINTS:
                                avg_d = sum([p[1] for p in c]) / len(c)
                                
                                if abs(avg_d - IDEAL_DIST) <= DIST_TOLERANCE:
                                    objects_at_ideal += 1
                                
                                if MIN_RANGE <= avg_d <= MAX_RANGE:
                                    valid_clusters_info.append((avg_d, c))
                        
                        valid_clusters_info.sort(key=lambda x: x[0])

                        sum_sin, sum_cos, sum_dist = 0.0, 0.0, 0.0
                        rep_sin, rep_cos = 0.0, 0.0 
                        
                        # 3. ベクトル合成計算
                        for idx, (avg_d, c) in enumerate(valid_clusters_info):
                            sum_dist += avg_d
                            
                            for ang, dist in c:
                                rad = math.radians(ang)
                                
                                # 【引力】
                                weight = dist / MAX_RANGE 
                                sum_sin += math.sin(rad) * weight
                                sum_cos += math.cos(rad) * weight
                                
                                # 【反発力】
                                if idx < 2:
                                    rep_weight = 1.0 / (dist + 0.3)
                                    rep_sin += math.sin(rad) * rep_weight
                                    rep_cos += math.cos(rad) * rep_weight

                        # 4. 中央判定と最終的な進路決定
                        if objects_at_ideal >= 4:
                            is_centered = 2
                        elif objects_at_ideal >= REQUIRED_OBJECTS:
                            is_centered = 1
                        else:
                            is_centered = 0
                        
                        if len(valid_clusters_info) > 0:
                            final_sin = sum_sin - (rep_sin * 15.0)
                            final_cos = sum_cos - (rep_cos * 15.0)
                            
                            total_avg_angle = int(math.degrees(math.atan2(final_sin, final_cos)) % 360)
                            total_avg_dist = int(sum_dist / len(valid_clusters_info))
                            
                            # コンソールへのprint出力のみ実行
                            print(f"Angle:{total_avg_angle} Dist:{total_avg_dist} Center:{is_centered} (Avoid Targets: {min(2, len(valid_clusters_info))}個)")
                        
                        scan_data = [0] * 360
                
                last_fsa = fsa
                diff = (lsa - fsa + 360.0) % 360.0
                step = diff / (record_count - 1) if record_count > 1 else 0
                for i in range(record_count):
                    off = 10 + i * 3
                    dist_mm = ((packet[off + 1] >> 2) | (packet[off + 2] << 6))
                    if dist_mm > 0:
                        angle_idx = int((fsa + (step * i)) % 360.0)
                        if 0 <= angle_idx < 360:
                            scan_data[angle_idx] = dist_mm / 10.0
            raw_buffer = raw_buffer[packet_len:]
