import time

from Fusion import Fusion


def main():
    print("Camera / LiDAR start")

    camera_ok, lidar_ok = Fusion.init()

    print(f"Camera: {camera_ok}")
    print(f"LiDAR : {lidar_ok}")

    try:
        while True:
            targets = Fusion.get_targets()

            if not targets:
                print("ボールなし")
                time.sleep(0.1)
                continue

            print(f"\n===== 検出数: {len(targets)} =====")

            for i, target in enumerate(targets):
                angle = target.get("angle")
                distance = target.get("lidar_distance")
                local_x = target.get("local_x")
                local_y = target.get("local_y")
                cluster_width = target.get("cluster_width")
                cluster_points = target.get("cluster_point_count", 0)
                cluster_diff = target.get("cluster_angle_diff")
                size = target.get("size")
                score = target.get("score")

                distance_text = "---" if distance is None else f"{distance:.2f} m"
                xy_text = (
                    "clusterなし"
                    if local_x is None or local_y is None
                    else f"x={local_x:+.2f}m y={local_y:+.2f}m"
                )
                width_text = "---" if cluster_width is None else f"{cluster_width:.2f}m"
                diff_text = "---" if cluster_diff is None else f"{cluster_diff:.1f}deg"

                print(
                    f"Ball {i + 1}: "
                    f"cam_angle={angle:.1f}deg, "
                    f"distance={distance_text}, "
                    f"{xy_text}, "
                    f"width={width_text}, "
                    f"points={cluster_points}, "
                    f"match_diff={diff_text}, "
                    f"size={size:.0f}, "
                    f"score={score:.3f}"
                )

            time.sleep(0.1)

    except KeyboardInterrupt:
        print("\n終了します")
    finally:
        Fusion.stop()


if __name__ == "__main__":
    main()
