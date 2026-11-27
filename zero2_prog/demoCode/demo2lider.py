import os
import ydlidar
import time
import math

class lidar:

    @classmethod
    def init(cls):
        cls.lidar = ydlidar.CYdLidar()
        cls.lidar.setlidaropt(
                ydlidar.LidarPropSerialPort,
                "/dev/ttyS0"
                )
        cls.lidar.setlidaropt(
                ydlidar.LidarPropSerialBaudrate,
                230400
                )

        if cls.lidar.initialize():
            if cls.lidar.turnOn():
                print("ok")
            else:
                print("don't turn")

        else:
            print("Failed init")


    @classmethod
    def main(cls):
        cls.init()
        scan = ydlidar.LaserScan()
        
        if cls.lidar.doProcessSimple(scan):
            print("="*30)
            print(type(scan))
            print(type(scan.points))
            for point in scan.points:
                print(type(point))
                print("="*30)
                print(point.angle)
                print(point.range)
                print("="*30)
                print(dir(point))

                break

        cls.lidar.turnOff()
        cls.lidar.disconnecting()

if __name__ == "__main__":
    lidar.main()

