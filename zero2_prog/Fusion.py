"""Non-blocking camera/LiDAR fusion layer for the threaded EndToEnd version."""

from camera_thread import CameraReader
from demoCode.lidar import Lidar
from lidar_cluster import LidarCluster
from param_zero import Param


class Fusion:
    @classmethod
    def init(cls):
        camera_ok = CameraReader.start()
        lidar_ok = Lidar.start()
        return camera_ok, lidar_ok

    @classmethod
    def stop(cls):
        CameraReader.stop()
        Lidar.stop()

    @classmethod
    def get_clusters(cls):
        """Return clusters from the newest LiDAR scan for diagnostics/testing."""
        if not Lidar.is_alive():
            return []

        scan = Lidar.get_scan(timeout=0.0)
        return LidarCluster.make_clusters(scan)

    @classmethod
    def get_targets(cls):
        targets = CameraReader.get_targets(max_age=Param.CAMERA_DATA_MAX_AGE)
        if not targets:
            return []

        scan = Lidar.get_scan(timeout=0.0) if Lidar.is_alive() else []
        clusters = LidarCluster.make_clusters(scan) if scan else []

        result = []
        for target in targets:
            fused = dict(target)

            # Keep the old diagnostic distance as a fallback so existing code
            # that only reads lidar_distance continues to work.
            fallback_distance = None
            camera_angle = None

            try:
                camera_angle = float(fused["angle"])
            except (KeyError, TypeError, ValueError):
                camera_angle = None

            if scan and camera_angle is not None:
                fallback_distance = Lidar.get_distance(camera_angle, scan)

            cluster = None
            if camera_angle is not None:
                cluster = LidarCluster.find_nearest_cluster(camera_angle, clusters)

            if cluster is None:
                fused["lidar_distance"] = fallback_distance
                fused["local_x"] = None
                fused["local_y"] = None
                fused["cluster_angle"] = None
                fused["cluster_angle_diff"] = None
                fused["cluster_width"] = None
                fused["cluster_point_count"] = 0
            else:
                fused["lidar_distance"] = cluster["distance"]
                fused["local_x"] = cluster["x"]
                fused["local_y"] = cluster["y"]
                fused["cluster_angle"] = cluster["angle"]
                fused["cluster_angle_diff"] = cluster["angle_diff"]
                fused["cluster_width"] = cluster["width"]
                fused["cluster_point_count"] = cluster["point_count"]

            result.append(fused)

        return result

    @classmethod
    def find_front_ball(cls, targets):
        if not targets:
            return None
        return max(targets, key=lambda target: target.get("size", 0))
