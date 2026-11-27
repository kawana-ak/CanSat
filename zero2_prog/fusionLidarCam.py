from aiCam.main_AIcamera import AIcam
from demoCode.lidar import Lidar
from soft_uart import SoftUART
import time
from bno055 import IMU


class Fusion:

    @classmethod
    def get_target(cls):
        SoftUART.send("REQ,IMU")

        start = time.time()

        while time.time() - start < 0.1:
            packet = SoftUART.read()

            if packet and packet.startswith("IMU"):
                data = packet.split(",")
                IMU.update(data[1], data[2], data[3])
                break

        target = AIcam.get_target()

        if target is None:
            return None

        distance = Lidar.get_distance(target["angle"])

        target["distance"] = distance

        return target

if __name__ == "__main__":

    AIcam.init()
    AIcam.startCam()

    Lidar.init()
    Lidar.start()

    try:
        while True:
            target = Fusion.get_target()
            print(target)

    finally:
        AIcam.stopCam()
        Lidar.stop()
