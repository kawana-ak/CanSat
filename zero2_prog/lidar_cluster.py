"""LiDAR point-cloud clustering helpers for the CanSat Zero2 program.

Input scan format is the same as Lidar.get_scan():
    [(angle_deg, distance_m), ...]

The first implementation intentionally stays simple:
- sort points by angle
- connect neighboring points only when both angular gap and XY gap are small
- discard tiny clusters as noise
- merge the 359deg/0deg boundary when it is physically continuous

No ball-shape filtering is done here.  This module only answers
"which LiDAR points appear to belong to one continuous object?".
"""

import math

from param_zero import Param


class LidarCluster:
    @staticmethod
    def _to_xy(angle_deg, distance_m):
        """Convert LiDAR polar coordinates to CanSat-local XY.

        Coordinate convention:
            +Y : LiDAR 0deg / CanSat forward
            +X : positive LiDAR angle direction
        """
        rad = math.radians(float(angle_deg))
        distance = float(distance_m)
        return distance * math.sin(rad), distance * math.cos(rad)

    @staticmethod
    def _angle_diff(angle_a, angle_b):
        """Return smallest absolute difference between two angles [deg]."""
        diff = abs(float(angle_a) - float(angle_b)) % 360.0
        return min(diff, 360.0 - diff)

    @classmethod
    def _is_same_cluster(cls, point_a, point_b, wrap=False):
        angle_a, distance_a = point_a
        angle_b, distance_b = point_b

        if wrap:
            angle_gap = (float(angle_b) + 360.0) - float(angle_a)
        else:
            angle_gap = float(angle_b) - float(angle_a)

        if angle_gap < 0.0 or angle_gap > Param.LIDAR_CLUSTER_MAX_ANGLE_GAP_DEG:
            return False

        x_a, y_a = cls._to_xy(angle_a, distance_a)
        x_b, y_b = cls._to_xy(angle_b, distance_b)
        point_gap = math.hypot(x_b - x_a, y_b - y_a)

        return point_gap <= Param.LIDAR_CLUSTER_MAX_POINT_GAP_M

    @classmethod
    def _make_cluster_info(cls, points):
        xy_points = [cls._to_xy(angle, distance) for angle, distance in points]

        center_x = sum(x for x, _ in xy_points) / len(xy_points)
        center_y = sum(y for _, y in xy_points) / len(xy_points)

        center_distance = math.hypot(center_x, center_y)
        center_angle = math.degrees(math.atan2(center_x, center_y)) % 360.0

        first_x, first_y = xy_points[0]
        last_x, last_y = xy_points[-1]
        width = math.hypot(last_x - first_x, last_y - first_y)

        distances = [float(distance) for _, distance in points]

        return {
            "angle": center_angle,
            "distance": center_distance,
            "x": center_x,
            "y": center_y,
            "width": width,
            "point_count": len(points),
            "min_distance": min(distances),
            "max_distance": max(distances),
            "points": list(points),
        }

    @classmethod
    def make_clusters(cls, scan):
        """Cluster one complete LiDAR scan.

        Returns a list of dictionaries.  Each dictionary contains the cluster
        center angle/distance, local XY, physical endpoint width and raw points.
        """
        if not scan:
            return []

        points = []
        for point in scan:
            try:
                angle, distance = point
                angle = float(angle) % 360.0
                distance = float(distance)
            except (TypeError, ValueError):
                continue

            if not math.isfinite(angle) or not math.isfinite(distance):
                continue
            if distance <= 0.0:
                continue

            points.append((angle, distance))

        if not points:
            return []

        points.sort(key=lambda p: p[0])

        raw_clusters = []
        current = [points[0]]

        for point in points[1:]:
            if cls._is_same_cluster(current[-1], point):
                current.append(point)
            else:
                raw_clusters.append(current)
                current = [point]

        raw_clusters.append(current)

        # A physical object can cross the 359deg -> 0deg boundary.
        if len(raw_clusters) >= 2:
            first = raw_clusters[0]
            last = raw_clusters[-1]
            if cls._is_same_cluster(last[-1], first[0], wrap=True):
                raw_clusters[0] = last + first
                raw_clusters.pop()

        clusters = []
        for cluster_points in raw_clusters:
            if len(cluster_points) < Param.LIDAR_CLUSTER_MIN_POINTS:
                continue
            clusters.append(cls._make_cluster_info(cluster_points))

        return clusters

    @classmethod
    def find_nearest_cluster(cls, angle_deg, clusters, max_angle_diff=None):
        """Find the LiDAR cluster closest to a camera target angle."""
        if not clusters:
            return None

        if max_angle_diff is None:
            max_angle_diff = Param.LIDAR_CLUSTER_CAMERA_MATCH_DEG

        target_angle = float(angle_deg) % 360.0
        best = None
        best_diff = None

        for cluster in clusters:
            diff = cls._angle_diff(target_angle, cluster["angle"])
            if best_diff is None or diff < best_diff:
                best = cluster
                best_diff = diff

        if best is None or best_diff > float(max_angle_diff):
            return None

        matched = dict(best)
        matched["angle_diff"] = best_diff
        return matched
