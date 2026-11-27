# logger.py

import csv
import json
import time
from datetime import datetime
from pathlib import Path
from threading import Lock


class Logger:
    """
    Zero2 common logger.

    This logger deliberately keeps the existing human-readable text log and
    adds a second, machine-readable CSV event log for ARLISS control-record
    submission/report generation.

    Existing text log:
        ./log/log_zero2.txt

    Structured event log (one file per program start):
        ./log/zero2_events_YYYYMMDD_HHMMSS.csv

    The event log is observational only. It does not send UART packets or
    control motors/sensors.
    """

    _log_path = None
    _event_log_path = None
    _initialized = False
    _lock = Lock()
    _start_monotonic = None

    EVENT_COLUMNS = [
        "timestamp",
        "elapsed_ms",
        "event",
        "source",
        "task",
        "state",
        "action",
        "frame_id",
        "target_count",
        "x",
        "y",
        "w",
        "h",
        "score",
        "angle",
        "size",
        "motor_steer",
        "motor_speed",
        "reason",
        "note",
        "extra_json",
    ]

    @classmethod
    def init(cls):
        """Prepare the text log and the structured submission event log."""
        with cls._lock:
            if cls._initialized:
                return

            current_dir = Path.cwd()
            log_dir = current_dir / "log"
            log_dir.mkdir(parents=True, exist_ok=True)

            # Keep the old filename so existing debugging workflow is unchanged.
            cls._log_path = log_dir / "log_zero2.txt"

            run_stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
            cls._event_log_path = log_dir / f"zero2_events_{run_stamp}.csv"
            cls._start_monotonic = time.monotonic()

            if cls._log_path.exists():
                print(f"既存のログファイルに追記します: {cls._log_path}")
            else:
                cls._log_path.touch()
                print(f"ログファイルを新規作成しました: {cls._log_path}")

            try:
                with cls._event_log_path.open("w", encoding="utf-8", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(cls.EVENT_COLUMNS)
                    f.flush()
                print(f"提出用イベントログ: {cls._event_log_path}")
            except Exception as e:
                # The added submission log must never prevent the rover program
                # from starting. Keep the pre-existing text log alive.
                cls._event_log_path = None
                print(f"WARNING: 提出用イベントログを作成できません: {e}")

            cls._initialized = True

            cls._write(
                source="SYSTEM",
                message="Zero2プログラムのログ記録を開始しました",
            )
            if cls._event_log_path is not None:
                cls._write_event(
                    source="SYSTEM",
                    event="SESSION_START",
                    note="Zero2 program logging started",
                )

    @classmethod
    def _timestamp(cls):
        return datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

    @classmethod
    def _elapsed_ms(cls):
        if cls._start_monotonic is None:
            return 0
        return int((time.monotonic() - cls._start_monotonic) * 1000.0)

    @classmethod
    def _write(cls, source, message):
        now = cls._timestamp()
        with cls._log_path.open(mode="a", encoding="utf-8") as log_file:
            log_file.write(f"[{now}] [{source}] {message}\n")
            log_file.flush()

    @classmethod
    def _normalize_value(cls, value):
        if value is None:
            return ""
        if isinstance(value, float):
            return f"{value:.6f}"
        return str(value)

    @classmethod
    def _write_event(cls, source, event, **fields):
        if cls._event_log_path is None:
            return

        known = set(cls.EVENT_COLUMNS)
        extra = {
            key: value
            for key, value in fields.items()
            if key not in known and value is not None
        }

        row = {
            "timestamp": cls._timestamp(),
            "elapsed_ms": cls._elapsed_ms(),
            "event": event,
            "source": source,
            "task": fields.get("task"),
            "state": fields.get("state"),
            "action": fields.get("action"),
            "frame_id": fields.get("frame_id"),
            "target_count": fields.get("target_count"),
            "x": fields.get("x"),
            "y": fields.get("y"),
            "w": fields.get("w"),
            "h": fields.get("h"),
            "score": fields.get("score"),
            "angle": fields.get("angle"),
            "size": fields.get("size"),
            "motor_steer": fields.get("motor_steer"),
            "motor_speed": fields.get("motor_speed"),
            "reason": fields.get("reason"),
            "note": fields.get("note"),
            "extra_json": (
                json.dumps(
                    extra,
                    ensure_ascii=False,
                    separators=(",", ":"),
                    default=str,
                )
                if extra
                else ""
            ),
        }

        with cls._event_log_path.open("a", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([cls._normalize_value(row[name]) for name in cls.EVENT_COLUMNS])
            f.flush()

    @classmethod
    def log(cls, source, message):
        """Append a human-readable debug message (existing behavior)."""
        if not cls._initialized:
            cls.init()

        with cls._lock:
            cls._write(source=str(source), message=str(message))

    @classmethod
    def event(cls, source, event, **fields):
        """
        Append one structured submission event.

        This method is intentionally independent from control logic. Callers
        only pass values they have already calculated.
        """
        if not cls._initialized:
            cls.init()

        try:
            with cls._lock:
                cls._write_event(source=str(source), event=str(event), **fields)
        except Exception as e:
            # Structured logging is best-effort and must not change mission behavior.
            try:
                print(f"WARNING: structured log write failed: {e}")
            except Exception:
                pass

    @classmethod
    def exception(cls, source, exception):
        cls.log(source, f"{type(exception).__name__}: {exception}")
        try:
            cls.event(
                source,
                "EXCEPTION",
                reason=f"{type(exception).__name__}: {exception}",
            )
        except Exception:
            # Logging must never mask the original exception path.
            pass

    @classmethod
    def get_log_path(cls):
        if not cls._initialized:
            cls.init()
        return cls._log_path

    @classmethod
    def get_event_log_path(cls):
        if not cls._initialized:
            cls.init()
        return cls._event_log_path
