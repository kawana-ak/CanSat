import threading
import time
from pathlib import Path

from aiCam.main_AIcamera import AIcam
from logger import Logger
from param_zero import Param


class CameraReader:
    """AI Camera reader thread. Sensor I/O only; never controls motors."""

    _thread = None
    _stop_event = None
    _lock = threading.Lock()
    # Picamera2 access is serialized between the inference reader and still capture.
    _camera_io_lock = threading.Lock()

    _latest_targets = []
    _latest_time = 0.0
    _frame_id = 0
    _last_error = None

    @classmethod
    def init(cls):
        if cls.is_alive():
            return True

        cls.stop()

        try:
            AIcam.init()
            AIcam.startCam()

            with cls._lock:
                cls._latest_targets = []
                cls._latest_time = 0.0
                cls._frame_id = 0
                cls._last_error = None

            cls._stop_event = threading.Event()
            cls._thread = threading.Thread(
                target=cls._reader_loop,
                name=Param.CAMERA_THREAD_NAME,
                daemon=True,
            )
            cls._thread.start()
            Logger.log("CAMERA-THREAD", "AI camera reader thread started")
            return True

        except Exception as e:
            Logger.exception("CAMERA-THREAD", e)
            cls.stop()
            return False

    @classmethod
    def start(cls):
        return True if cls.is_alive() else cls.init()

    @classmethod
    def stop(cls):
        event = cls._stop_event
        if event is not None:
            event.set()

        thread = cls._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=Param.CAMERA_THREAD_JOIN_TIMEOUT)

        try:
            if AIcam.cam is not None:
                AIcam.stopCam()
        except Exception as e:
            Logger.exception("CAMERA-THREAD", e)

        cls._thread = None
        cls._stop_event = None

    @classmethod
    def _reader_loop(cls):
        while cls._stop_event is not None and not cls._stop_event.is_set():
            try:
                with cls._camera_io_lock:
                    targets = AIcam.get_targets()
                now = time.monotonic()
                snapshot = [dict(target) for target in targets]

                with cls._lock:
                    cls._latest_targets = snapshot
                    cls._latest_time = now
                    cls._frame_id += 1
                    cls._last_error = None

            except Exception as e:
                with cls._lock:
                    cls._last_error = repr(e)
                Logger.exception("CAMERA-THREAD", e)
                time.sleep(0.05)


    @classmethod
    def capture_image(cls, filename):
        """Save one still image from the already-running AI camera."""
        path = Path(filename)
        path.parent.mkdir(parents=True, exist_ok=True)

        if AIcam.cam is None:
            Logger.log("CAMERA-THREAD", "capture_image failed: camera is not initialized")
            return False

        try:
            # get_targets() and capture_file() both talk to Picamera2, so keep
            # them mutually exclusive. The inference thread resumes immediately
            # after the one still image has been written.
            with cls._camera_io_lock:
                AIcam.cam.capture_file(str(path))

            Logger.log("CAMERA-THREAD", f"still image saved: {path}")
            Logger.event(
                "CAMERA-THREAD",
                "CAMERA_STILL_SAVED",
                task="3DSCAN",
                state="3DSCAN",
                action="CAPTURE",
                note=str(path),
            )
            return True

        except Exception as e:
            Logger.exception("CAMERA-THREAD", e)
            return False

    @classmethod
    def get_snapshot(cls):
        """
        0 m制御用のatomic camera snapshot。

        同じlock内でtargets/frame_id/update時刻を取得するため、
        15 FPSより速く制御loopを回しても同一frameを複数回
        lock-confirmationに数えないために使える。
        """
        with cls._lock:
            targets = [dict(target) for target in cls._latest_targets]
            updated = cls._latest_time
            frame_id = cls._frame_id
            last_error = cls._last_error

        now = time.monotonic()
        age = None if updated <= 0 else max(0.0, now - updated)

        return {
            "targets": targets,
            "updated": updated,
            "age": age,
            "frame_id": frame_id,
            "last_error": last_error,
            "alive": cls.is_alive(),
        }

    @classmethod
    def get_targets(cls, max_age=None):
        with cls._lock:
            targets = [dict(target) for target in cls._latest_targets]
            updated = cls._latest_time

        if updated <= 0:
            return []

        if max_age is not None and time.monotonic() - updated > float(max_age):
            return []

        return targets

    @classmethod
    def get_target(cls, max_age=None):
        targets = cls.get_targets(max_age=max_age)
        if not targets:
            return None
        return max(targets, key=lambda target: target.get("size", 0))

    @classmethod
    def is_alive(cls):
        return bool(cls._thread is not None and cls._thread.is_alive())

    @classmethod
    def get_info(cls):
        with cls._lock:
            latest_time = cls._latest_time
            frame_id = cls._frame_id
            target_count = len(cls._latest_targets)
            last_error = cls._last_error

        return {
            "alive": cls.is_alive(),
            "frame_id": frame_id,
            "target_count": target_count,
            "latest_time": latest_time,
            "latest_age": None if latest_time <= 0 else max(0.0, time.monotonic() - latest_time),
            "last_error": last_error,
        }
