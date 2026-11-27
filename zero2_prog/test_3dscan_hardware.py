#!/usr/bin/env python3
"""
3D scan bench test for Zero2.

This test intentionally bypasses the normal mission/GPS/GoalApproach flow and
checks only the newly integrated 3D-scan sequence:

    1) start AI Camera
    2) save exactly one still image (retrying the same filename on failure)
    3) run the LiDAR + servo 3D scanner twice
    4) verify that both CSV files contain at least one data row

No motor drive command and no Pico SoftUART command are issued by this script.

Quick bench test:
    python3 test_3dscan_hardware.py

Mission-duration test (60 s x 2):
    python3 test_3dscan_hardware.py --duration 60
"""

import argparse
import csv
import importlib.util
import sys
import time
from datetime import datetime
from pathlib import Path

from camera_thread import CameraReader


SCRIPT_DIR = Path(__file__).resolve().parent
SCANNER_PATH = SCRIPT_DIR / "3dScanLidar_v2.py"
DEFAULT_OUTPUT_DIR = SCRIPT_DIR / "log" / "3dscan_test"
SCAN_COUNT = 2
PHOTO_RETRY_COUNT = 3
PHOTO_RETRY_INTERVAL_SEC = 0.20
CAMERA_WARMUP_SEC = 2.0
INTER_SCAN_DELAY_SEC = 0.5


def load_scanner_module():
    """Load 3dScanLidar_v2.py even though its filename begins with a digit."""
    if not SCANNER_PATH.exists():
        raise FileNotFoundError(f"3D scanner not found: {SCANNER_PATH}")

    spec = importlib.util.spec_from_file_location("cansat_3d_scanner", SCANNER_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"Failed to load scanner module: {SCANNER_PATH}")

    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def capture_one_photo(photo_path: Path) -> bool:
    """Capture one image file. Retries always overwrite/use the same path."""
    for attempt in range(1, PHOTO_RETRY_COUNT + 1):
        print(f"[CAMERA] capture attempt {attempt}/{PHOTO_RETRY_COUNT}: {photo_path}")
        if CameraReader.capture_image(photo_path):
            if photo_path.exists() and photo_path.stat().st_size > 0:
                print(f"[CAMERA] OK: {photo_path} ({photo_path.stat().st_size} bytes)")
                return True

        if attempt < PHOTO_RETRY_COUNT:
            time.sleep(PHOTO_RETRY_INTERVAL_SEC)

    print("[CAMERA] FAILED: still image was not saved")
    return False


def count_csv_data_rows(csv_path: Path) -> int:
    """Count rows after the CSV header."""
    if not csv_path.exists():
        return 0

    try:
        with csv_path.open("r", newline="") as f:
            reader = csv.reader(f)
            next(reader, None)  # header
            return sum(1 for row in reader if row)
    except Exception as exc:
        print(f"[VERIFY] CSV read error: {csv_path}: {exc}")
        return 0


def parse_args():
    parser = argparse.ArgumentParser(
        description="AI Camera 1 photo + LiDAR/servo 3D scan x2 bench test"
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=10.0,
        help="duration of EACH 3D scan in seconds (default: 10; mission: 60)",
    )
    parser.add_argument(
        "--lidar-offset",
        type=float,
        default=0.0,
        help="LiDAR angle offset in degrees (default: 0.0)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=DEFAULT_OUTPUT_DIR,
        help=f"output directory (default: {DEFAULT_OUTPUT_DIR})",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()

    if args.duration <= 0:
        print("ERROR: --duration must be > 0")
        return 2

    output_dir = args.output_dir.expanduser()
    if not output_dir.is_absolute():
        output_dir = (Path.cwd() / output_dir).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    scan_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    photo_path = output_dir / f"test_{scan_id}_camera.jpg"
    lidar_paths = [
        output_dir / f"test_{scan_id}_lidar_{index:02d}.csv"
        for index in range(1, SCAN_COUNT + 1)
    ]

    print("=" * 64)
    print("Zero2 3D scan hardware test")
    print("  Camera still : 1 file")
    print(f"  3D scans     : {SCAN_COUNT} runs")
    print(f"  Scan duration: {args.duration:.1f} s each")
    print(f"  LiDAR offset : {args.lidar_offset:+.2f} deg")
    print(f"  Output       : {output_dir}")
    print("  Motor/Pico   : not controlled by this test")
    print("=" * 64)

    photo_ok = False
    scan_results = []
    camera_initialized = False

    try:
        # 1. Camera start. Keep the camera reader alive during the LiDAR scans,
        #    matching the integrated Zero2 mission sequence as closely as possible.
        print("\n[1/3] Starting AI Camera...")
        camera_initialized = bool(CameraReader.init())
        if camera_initialized:
            print(f"[CAMERA] initialized; warm-up {CAMERA_WARMUP_SEC:.1f} s")
            time.sleep(CAMERA_WARMUP_SEC)
            photo_ok = capture_one_photo(photo_path)
        else:
            print("[CAMERA] initialization FAILED")

        # 2. LiDAR + servo scanner x2.
        print("\n[2/3] Loading 3D scanner...")
        scanner = load_scanner_module()

        for index, log_path in enumerate(lidar_paths, start=1):
            print("\n" + "-" * 64)
            print(f"[SCAN {index}/{SCAN_COUNT}] START -> {log_path}")
            started = time.monotonic()

            try:
                scan_ok, actual_log = scanner.main(
                    waitTime=args.duration,
                    lidar_angle_offset=args.lidar_offset,
                    log_filename=str(log_path),
                )
            except Exception as exc:
                scan_ok = False
                actual_log = str(log_path)
                print(f"[SCAN {index}/{SCAN_COUNT}] EXCEPTION: {exc!r}")

            elapsed = time.monotonic() - started
            actual_path = Path(actual_log)
            rows = count_csv_data_rows(actual_path)
            verified_ok = bool(scan_ok and actual_path.exists() and rows > 0)
            scan_results.append((verified_ok, actual_path, rows, elapsed))

            print(
                f"[SCAN {index}/{SCAN_COUNT}] "
                f"{'OK' if verified_ok else 'FAILED'} | "
                f"rows={rows} | elapsed={elapsed:.1f}s"
            )

            if index < SCAN_COUNT:
                time.sleep(INTER_SCAN_DELAY_SEC)

    except KeyboardInterrupt:
        print("\n[TEST] Interrupted by user")
    except Exception as exc:
        print(f"\n[TEST] ERROR: {exc!r}")
    finally:
        # Stop the test-owned camera cleanly. The actual mission keeps it alive
        # because it is used again by the following 0 m goal process.
        if camera_initialized or CameraReader.is_alive():
            print("\n[3/3] Stopping AI Camera...")
            try:
                CameraReader.stop()
            except Exception as exc:
                print(f"[CAMERA] stop error: {exc!r}")

    print("\n" + "=" * 64)
    print("TEST SUMMARY")
    print(f"Camera photo : {'PASS' if photo_ok else 'FAIL'}")
    print(f"  {photo_path}")

    # Ensure both expected scan slots are shown even after an early exception.
    for index in range(1, SCAN_COUNT + 1):
        if index <= len(scan_results):
            ok, path, rows, elapsed = scan_results[index - 1]
            print(
                f"LiDAR scan {index}: {'PASS' if ok else 'FAIL'} "
                f"(rows={rows}, {elapsed:.1f}s)"
            )
            print(f"  {path}")
        else:
            print(f"LiDAR scan {index}: NOT RUN")
            print(f"  {lidar_paths[index - 1]}")

    all_scans_ok = (
        len(scan_results) == SCAN_COUNT
        and all(result[0] for result in scan_results)
    )
    overall_ok = photo_ok and all_scans_ok
    print("-" * 64)
    print(f"OVERALL: {'PASS' if overall_ok else 'FAIL'}")
    print("=" * 64)

    return 0 if overall_ok else 1


if __name__ == "__main__":
    sys.exit(main())

