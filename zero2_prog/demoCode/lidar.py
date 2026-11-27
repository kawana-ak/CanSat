"""
LiDAR public API for the CanSat Zero2 program.

UART access is intentionally NOT implemented in this file.
All /dev/serial0 reads, packet framing, checksum validation and scan assembly
run in the dedicated daemon thread implemented by demoCode/lidar_thread.py.

Other modules should import only:
    from demoCode.lidar import Lidar
"""

from demoCode.lidar_thread import LidarReader


class Lidar:
    @classmethod
    def init(cls):
        return LidarReader.init()

    @classmethod
    def start(cls):
        return LidarReader.start()

    @classmethod
    def stop(cls):
        return LidarReader.stop()

    @classmethod
    def is_alive(cls):
        return LidarReader.is_alive()

    @classmethod
    def get_thread_info(cls):
        return LidarReader.get_thread_info()

    @classmethod
    def get_scan(cls, after_time=None, timeout=0.0):
        return LidarReader.get_scan(
            after_time=after_time,
            timeout=timeout,
        )

    @classmethod
    def get_distance(cls, angle, scan):
        return LidarReader.get_distance(angle, scan)

    @classmethod
    def get_stats(cls):
        return LidarReader.get_stats()


if __name__ == "__main__":
    import time
    from logger import Logger

    Logger.init()
    try:
        if not Lidar.init():
            raise SystemExit(1)

        print("thread:", Lidar.get_thread_info())

        while True:
            scan = Lidar.get_scan(timeout=0.5)
            print(
                "points=", len(scan),
                "alive=", Lidar.is_alive(),
                "stats=", Lidar.get_stats(),
            )
            time.sleep(1.0)

    except KeyboardInterrupt:
        pass
    finally:
        Lidar.stop()
        Logger.stop()
