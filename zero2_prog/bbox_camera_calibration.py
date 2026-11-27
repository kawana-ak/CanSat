"""Read-only bbox logger for tuning the 0 m goal parameters.

Examples:
    python3 bbox_camera_calibration.py --label outside_120cm --duration 10
    python3 bbox_camera_calibration.py --label desired_0m_stop --duration 10

This script NEVER sends a motor command.
"""

import argparse
import csv
from datetime import datetime
from pathlib import Path
import time

from camera_thread import CameraReader
from param_zero import Param


def target_size(target):
    return float(target.get("size", float(target.get("w", 0)) * float(target.get("h", 0))))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", default="unlabeled")
    parser.add_argument("--duration", type=float, default=10.0)
    parser.add_argument("--interval", type=float, default=0.20)
    args = parser.parse_args()

    log_dir = Path("log")
    log_dir.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    path = log_dir / f"bbox_calibration_{args.label}_{stamp}.csv"

    if not CameraReader.init():
        raise RuntimeError("CameraReader.init() failed")

    fields = [
        "elapsed_sec",
        "label",
        "count",
        "order",
        "angle",
        "x",
        "y",
        "w",
        "h",
        "size",
        "score",
        "middle_ratio",
        "is_angular_middle",
    ]

    print(f"Logging to: {path}")
    print("Motor is NOT controlled by this test.")
    print("Keep the rover and markers stationary during one recording.")

    start = time.monotonic()

    try:
        with path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=fields)
            writer.writeheader()

            while time.monotonic() - start < args.duration:
                elapsed = time.monotonic() - start
                targets = CameraReader.get_targets(max_age=Param.CAMERA_DATA_MAX_AGE)
                ordered = sorted(targets, key=lambda t: float(t.get("angle", 0.0)))

                middle_ratio = None
                middle_index = None
                if len(ordered) == 3:
                    left, middle, right = ordered
                    ref = min(target_size(left), target_size(right))
                    if ref > 0:
                        middle_ratio = target_size(middle) / ref
                    middle_index = 1

                summary = []
                for index, target in enumerate(ordered):
                    size = target_size(target)
                    summary.append(f"{float(target['angle']):+5.1f}deg/{size:7.0f}")
                    writer.writerow(
                        {
                            "elapsed_sec": f"{elapsed:.3f}",
                            "label": args.label,
                            "count": len(ordered),
                            "order": index,
                            "angle": f"{float(target.get('angle', 0.0)):.3f}",
                            "x": target.get("x"),
                            "y": target.get("y"),
                            "w": target.get("w"),
                            "h": target.get("h"),
                            "size": f"{size:.3f}",
                            "score": target.get("score"),
                            "middle_ratio": "" if middle_ratio is None else f"{middle_ratio:.4f}",
                            "is_angular_middle": int(index == middle_index),
                        }
                    )

                ratio_text = "---" if middle_ratio is None else f"{middle_ratio:.3f}"
                print(
                    f"t={elapsed:5.2f}s count={len(ordered)} ratio={ratio_text} "
                    + " | ".join(summary)
                )
                time.sleep(max(0.02, args.interval))

    finally:
        CameraReader.stop()

    print(f"Saved: {path}")


if __name__ == "__main__":
    main()
