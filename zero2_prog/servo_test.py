import time
import os

class HardwareSG90:
    def __init__(self, chip_num=0, channel=1):
        self.pwm_path = "/sys/class/pwm/pwmchip{}/pwm{}".format(chip_num, channel)
        export_path = "/sys/class/pwm/pwmchip{}/export".format(chip_num)

        if not os.path.exists(self.pwm_path):
            with open(export_path, "w") as f:
                f.write(str(channel))
            time.sleep(0.1)

        with open("{}/period".format(self.pwm_path), "w") as f:
            f.write("20000000") # 20ms
        with open("{}/enable".format(self.pwm_path), "w") as f:
            f.write("1")

    def set_angle(self, angle):
        # 0〜180度の指定を、-90〜90度に変換して計算
        angle_shifted = angle - 90.0
        angle_shifted = max(-90, min(90, angle_shifted))
        duty_ns = int(500000 + (angle_shifted + 90) * (2400000 - 500000) / 180)
        with open("{}/duty_cycle".format(self.pwm_path), "w") as f:
            f.write(str(duty_ns))

def main():
    print("サーボの初期化中...")
    # チップ0、チャンネル1 (GPIO 13)
    servo = HardwareSG90(chip_num=0, channel=1)
    
    print("テスト開始。終了するには Ctrl+C を押してください。")
    try:
        while True:
            # 45度から120度へ
            for angle in range(45, 121, 1):
                servo.set_angle(angle)
                time.sleep(0.01)
            
            # 120度から45度へ
            for angle in range(120, 44, -1):
                servo.set_angle(angle)
                time.sleep(0.01)
                
    except KeyboardInterrupt:
        print("\nテスト終了")

if __name__ == "__main__":
    main()
