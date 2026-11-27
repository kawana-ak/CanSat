from soft_uart import SoftUART
import time
from logger import Logger

class Motor:

    @classmethod
    def drive(cls,angle , speed):
        angle = max(-1.0, min(1.0, angle))
        speed = max(0, min(100, speed))

        Logger.log(
            "Motor",
            f"angle={angle}, speed={speed}"
        )

        SoftUART.send(
            f"MOT,{angle:.2f},{int(speed)}"
        )


    @classmethod
    def drive_wide(cls, angle, speed):
        """
        0 m探索/脱出専用。

        PicoのMotor.direct_motor_drive()はangle ±2まで対応しており、
        ±2では左右輪が逆回転してその場旋回する。

        既存drive()は±1 clampのまま変更しないため、
        GoalApproach等の既存処理には影響しない。
        """
        angle = max(-2.0, min(2.0, float(angle)))
        speed = max(0, min(100, int(speed)))

        Logger.log(
            "Motor",
            f"wide angle={angle}, speed={speed}"
        )

        SoftUART.send(
            f"MOT,{angle:.2f},{speed}"
        )

    @classmethod
    def slowstop(cls):
        SoftUART.send("MOT,0.00,40")
        time.sleep(0.5)
        SoftUART.send("MOT,0.00,20")
        time.sleep(0.5)
        SoftUART.send("MOT,0.00,0")
        Logger.log("Motor", "モーター停止")

    @classmethod
    def stop(cls):
        SoftUART.send("MOT,0.00,0")
        Logger.log("Motor","モータ停止")




if __name__ == "__main__":

    print("===== Motor Test =====")

    SoftUART.init()

    try:

        while True:

            print("Forward")
            Motor.drive(0, 100)
            time.sleep(3)

            print("Left")
            Motor.drive(-1, 100)
            time.sleep(3)

            print("Right")
            Motor.drive(1, 100)
            time.sleep(3)

            print("Stop")
            Motor.stop()
            time.sleep(3)

    except KeyboardInterrupt:
        print("Exit")
        Motor.stop()
        SoftUART.close()
