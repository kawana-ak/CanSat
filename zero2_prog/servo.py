import time
import threading
from gpiozero import AngularServo
from gpiozero.pins.pigpio import PiGPIOFactory

# sudo apt install pigpio
# sudo systemctl start pigpiod

factory = PiGPIOFactory()

servo = AngularServo(
    17,
    pin_factory=factory,
    min_angle=0,
    max_angle=180
)

# 初期角度を90度に変更
servo_angle = 90
angle_lock = threading.Lock()

STEP = 1
INTERVAL = 0.008   # 8ms

running = True


def set_angle(a):
    global servo_angle

    servo.angle = a

    with angle_lock:
        servo_angle = a


def get_angle():
    with angle_lock:
        return servo_angle


def servo_loop():
    direction = 1
    # スタートの角度を90度に設定
    angle = 90

    next_time = time.perf_counter()

    while running:

        set_angle(angle)

        angle += STEP * direction

        # 上限を180度に変更
        if angle >= 180:
            angle = 180
            direction = -1

        # 下限を90度に変更
        elif angle <= 90:
            angle = 90
            direction = 1

        next_time += INTERVAL

        sleep_time = next_time - time.perf_counter()

        if sleep_time > 0:
            time.sleep(sleep_time)


def start():
    t = threading.Thread(
        target=servo_loop,
        daemon=True
    )
    t.start()
