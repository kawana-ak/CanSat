#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
lidar_csv_to_ply_stdlib.py

依存ライブラリ不要（pandas / numpy 不要）で、
2D LiDAR + サーボ角CSVを3D点群 PLY に変換する。

入力CSV:
    timestamp,servo_angle,lidar_angle,distance_cm

例:
    python3 lidar_csv_to_ply_stdlib.py lidar_log.csv \
        --servo-zero-deg 70 \
        --min-distance-cm 8 \
        --max-distance-cm 800

上下が逆の場合:
    python3 lidar_csv_to_ply_stdlib.py lidar_log.csv \
        --servo-zero-deg 70 \
        --pitch-sign -1

LiDAR正面方向を補正する場合:
    --lidar-zero-offset-deg -5
"""

import argparse
import csv
import math
from pathlib import Path


def wrap180(deg):
    return (deg + 180.0) % 360.0 - 180.0


def convert_point(distance_cm, lidar_deg, servo_deg,
                  servo_zero_deg, pitch_sign, lidar_zero_offset_deg):
    r = distance_cm / 100.0

    theta = math.radians(
        wrap180(lidar_deg + lidar_zero_offset_deg)
    )

    pitch = math.radians(
        pitch_sign * (servo_deg - servo_zero_deg)
    )

    # 2D LiDAR平面上
    x0 = r * math.cos(theta)
    y0 = r * math.sin(theta)

    # サーボのピッチ回転を反映
    x = x0 * math.cos(pitch)
    y = y0
    z = x0 * math.sin(pitch)

    return x, y, z


def main():
    parser = argparse.ArgumentParser(
        description="2D LiDAR + servo CSV -> 3D PLY (stdlib only)"
    )
    parser.add_argument("csv_file")
    parser.add_argument(
        "--output",
        default=None,
        help="出力PLY。省略時は入力名_pointcloud.ply"
    )
    parser.add_argument(
        "--servo-zero-deg",
        type=float,
        required=True,
        help="LiDAR走査面が水平になるサーボ角。今回なら 70"
    )
    parser.add_argument(
        "--pitch-sign",
        type=int,
        choices=(-1, 1),
        default=1,
        help="上下が逆なら -1"
    )
    parser.add_argument(
        "--lidar-zero-offset-deg",
        type=float,
        default=0.0,
        help="LiDAR 0度方向の補正"
    )
    parser.add_argument(
        "--min-distance-cm",
        type=float,
        default=8.0,
        help="これ未満を除外"
    )
    parser.add_argument(
        "--max-distance-cm",
        type=float,
        default=800.0,
        help="これ超過を除外"
    )

    args = parser.parse_args()

    src = Path(args.csv_file)

    if args.output is None:
        dst = src.with_name(src.stem + "_pointcloud.ply")
    else:
        dst = Path(args.output)

    points = []
    total = 0
    rejected = 0

    with src.open(newline="", encoding="utf-8") as fp:
        reader = csv.DictReader(fp)

        required = {
            "servo_angle",
            "lidar_angle",
            "distance_cm",
        }

        if not required.issubset(reader.fieldnames or []):
            raise ValueError(
                "CSVに servo_angle, lidar_angle, distance_cm が必要です"
            )

        for row in reader:
            total += 1

            try:
                servo = float(row["servo_angle"])
                lidar = float(row["lidar_angle"])
                distance = float(row["distance_cm"])
            except (ValueError, TypeError):
                rejected += 1
                continue

            if not (
                args.min_distance_cm
                <= distance
                <= args.max_distance_cm
            ):
                rejected += 1
                continue

            x, y, z = convert_point(
                distance,
                lidar,
                servo,
                args.servo_zero_deg,
                args.pitch_sign,
                args.lidar_zero_offset_deg,
            )

            points.append((x, y, z))

    with dst.open("w", encoding="ascii") as fp:
        fp.write("ply\n")
        fp.write("format ascii 1.0\n")
        fp.write("comment CanSat 2D LiDAR + pitch servo 3D point cloud\n")
        fp.write(
            f"comment servo_zero_deg {args.servo_zero_deg}\n"
        )
        fp.write(
            f"comment pitch_sign {args.pitch_sign}\n"
        )
        fp.write(
            f"comment lidar_zero_offset_deg "
            f"{args.lidar_zero_offset_deg}\n"
        )
        fp.write(f"element vertex {len(points)}\n")
        fp.write("property float x\n")
        fp.write("property float y\n")
        fp.write("property float z\n")
        fp.write("end_header\n")

        for x, y, z in points:
            fp.write(f"{x:.6f} {y:.6f} {z:.6f}\n")

    print("=== 3D点群変換完了 ===")
    print(f"入力: {src}")
    print(f"出力: {dst}")
    print(f"入力点数: {total}")
    print(f"採用点数: {len(points)}")
    print(f"除外点数: {rejected}")
    print(f"水平サーボ角: {args.servo_zero_deg:.2f} deg")
    print(f"pitch_sign: {args.pitch_sign:+d}")
    print(
        f"距離フィルタ: "
        f"{args.min_distance_cm:.1f} - "
        f"{args.max_distance_cm:.1f} cm"
    )


if __name__ == "__main__":
    main()

