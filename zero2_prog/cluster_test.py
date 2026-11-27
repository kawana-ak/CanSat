"""Standalone LiDAR cluster test.

Run this before any motor-control integration.  It prints every cluster from
one fresh scan so POINT_GAP / ANGLE_GAP / MIN_POINTS can be tuned safely.
"""

import time

from demoCode.lidar import Lidar
from lidar_cluster import LidarCluster
from logger import Logger


def main():
    Logger.init()

    if not Lidar.init():
        print("LiDAR init failed")
        Logger.stop()
        return

    if not Lidar.start():
        print("LiDAR start failed")
        Logger.stop()
        return

    try:
        while True:
            scan = Lidar.get_scan(timeout=0.5)
            clusters = LidarCluster.make_clusters(scan)

            print(
                "\n===== LiDAR clusters =====",
                "points=", len(scan),
                "clusters=", len(clusters),
            )

            for index, cluster in enumerate(clusters):
                print(
                    f"[{index:02d}] "
                    f"angle={cluster['angle']:6.1f} deg  "
                    f"distance={cluster['distance']:5.2f} m  "
                    f"x={cluster['x']:+5.2f} m  "
                    f"y={cluster['y']:+5.2f} m  "
                    f"width={cluster['width']:5.2f} m  "
                    f"points={cluster['point_count']:3d}"
                )

            time.sleep(0.5)

    except KeyboardInterrupt:
        pass
    finally:
        Lidar.stop()
        Logger.stop()


if __name__ == "__main__":
    main()
