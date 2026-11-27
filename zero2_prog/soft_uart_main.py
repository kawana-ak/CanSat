# main.py という名前で保存（soft_uart.pyと同じフォルダに置くこと）
import time
from soft_uart import SoftUART

# インスタンスの作成（ピンを指定するだけ）
SoftUART.init()

print("ローバー制御システム起動...")

try:
    while True:
        # 1. Picoに非同期でコマンドを投げる
        SoftUART.send("MOVE_FORWARD")
        print("Picoへ送信: MOVE_FORWARD")
        
        # 2. Picoからの返信をチェックする（ノンブロッキング）
        pico_reply = SoftUART.read()
        if pico_reply:
            print(f"Picoからの受信: {pico_reply}")
            
        time.sleep(0.5)

except KeyboardInterrupt:
    print("\nローバーシステムを安全に停止します。")
    pico_uart.close()
