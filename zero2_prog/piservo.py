import time
import pigpio

def main():
    # pigpioデーモンに接続
    pi = pigpio.pi()
    if not pi.connected:
        print("pigpioデーモンに接続できません。sudo systemctl status pigpiod を確認してください。")
        return

    print("テスト開始。Ctrl+Cで終了。")
    try:
        while True:
            # pi.hardware_PWM(ピン番号, 周波数Hz, デューティ比)
            # デューティ比は 1000000 が 100%
            # 50Hz(20ms)において、0.5ms〜2.4msのパルス幅を指定

            print("45度へ移動")
            # 48750 = 4.875% = 約0.975ms (45度相当)
            pi.hardware_PWM(13, 50, 48750)
            time.sleep(1.0)
            
            print("120度へ移動")
            # 88333 = 8.833% = 約1.766ms (120度相当)
            pi.hardware_PWM(13, 50, 88333)
            time.sleep(1.0)
                
    except KeyboardInterrupt:
        print("\nテスト終了")
    finally:
        # PWM信号を停止して終了
        pi.hardware_PWM(13, 0, 0)
        pi.stop()

if __name__ == "__main__":
    main()
