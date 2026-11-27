import math
import serial
import threading
import time

from logger import Logger
from param_zero import Param


class LidarReader:
    """
    YDLIDAR T-mini Plus dedicated UART reader thread.

    IMPORTANT:
      This class is the ONLY owner of /dev/serial0.
      main_zero2 / Fusion / GoalApproach must never read the serial port directly.

    The public facade for the rest of the project is demoCode/lidar.py.
    YDLIDAR T-mini Plus direct UART reader.

    YDLidar-SDK / Python ydlidar binding is not used.
    /dev/serial0 is owned only by this class and is read continuously by a
    background thread. Received packets are validated with the checksum
    defined by the official YDLIDAR communication protocol.

    Packet format used here (intensity mode):
        PH(2) CT(1) LSN(1) FSA(2) LSA(2) CS(2) [I(1)+D(2)] * LSN

    Important design points:
      - corrupt packets are discarded, then the parser searches the next AA55
        header instead of passing bad ranges to GoalApproach
      - only the most recent complete revolution is retained
      - get_scan(after_time=...) can wait for a scan produced AFTER Motor STOP
      - cumulative UART statistics are available for physical-noise diagnosis
    """

    HEADER = b"\xAA\x55"  # 0x55AA, little-endian byte order
    START_SCAN = b"\xA5\x60"
    STOP_SCAN = b"\xA5\x65"

    _ser = None
    _thread = None
    _stop_event = None
    _condition = threading.Condition()
    _buffer = bytearray()

    _current_scan = []
    _latest_scan = []
    _latest_scan_time = 0.0
    _detected_point_bytes = None

    _stats = {
        "bytes": 0,
        "packet_ok": 0,
        "zero_packet_ok": 0,
        "normal_packet_ok": 0,
        "checksum_ng": 0,
        "checksum_ng_zero": 0,
        "checksum_ng_normal": 0,
        "invalid_lsn": 0,
        "resync_bytes": 0,
        "scans": 0,
        "serial_errors": 0,
    }

    _last_diag_time = 0.0
    _last_diag_snapshot = None
    _last_bad_packet_log_time = 0.0

    @classmethod
    def _reset_state(cls):
        with cls._condition:
            cls._buffer = bytearray()
            cls._current_scan = []
            cls._latest_scan = []
            cls._latest_scan_time = 0.0
            cls._detected_point_bytes = None
            cls._stats = {
                "bytes": 0,
                "packet_ok": 0,
                "zero_packet_ok": 0,
                "normal_packet_ok": 0,
                "checksum_ng": 0,
                "checksum_ng_zero": 0,
                "checksum_ng_normal": 0,
                "invalid_lsn": 0,
                "resync_bytes": 0,
                "scans": 0,
                "serial_errors": 0,
            }
            cls._condition.notify_all()

        cls._last_diag_time = time.monotonic()
        cls._last_diag_snapshot = cls.get_stats()
        cls._last_bad_packet_log_time = 0.0

    @classmethod
    def init(cls):
        if cls._thread is not None and cls._thread.is_alive():
            return True

        cls.stop()
        cls._reset_state()

        try:
            cls._ser = serial.Serial(
                Param.LIDAR_PORT,
                Param.LIDAR_BAUDRATE,
                timeout=Param.LIDAR_SERIAL_TIMEOUT,
            )

            # Ensure that a previous process did not leave scan mode active.
            try:
                cls._ser.write(cls.STOP_SCAN)
                cls._ser.flush()
                time.sleep(0.05)
            except Exception:
                pass

            try:
                cls._ser.reset_input_buffer()
            except Exception:
                pass

            cls._ser.write(cls.START_SCAN)
            cls._ser.flush()

            cls._stop_event = threading.Event()
            cls._thread = threading.Thread(
                target=cls._reader_loop,
                name=Param.LIDAR_THREAD_NAME,
                daemon=True,
            )
            cls._thread.start()

            Logger.log(
                "LIDAR-UART",
                (
                    f"direct UART started port={Param.LIDAR_PORT} "
                    f"baud={Param.LIDAR_BAUDRATE} point_bytes={Param.LIDAR_POINT_BYTES or 'auto'}"
                ),
            )
            print(
                f"Lidar direct UART: {Param.LIDAR_PORT} "
                f"@ {Param.LIDAR_BAUDRATE}"
            )

            # Give the reader a short opportunity to publish the first scan.
            deadline = time.monotonic() + Param.LIDAR_INIT_WAIT
            with cls._condition:
                while not cls._latest_scan and time.monotonic() < deadline:
                    cls._condition.wait(timeout=0.05)

            return True

        except Exception as e:
            Logger.exception("LIDAR-UART", e)
            print(f"Lidar direct UART init failed: {e}")
            cls.stop()
            return False

    @classmethod
    def start(cls):
        if cls._thread is not None and cls._thread.is_alive():
            return True
        return cls.init()

    @classmethod
    def stop(cls):
        stop_event = cls._stop_event
        if stop_event is not None:
            stop_event.set()

        ser = cls._ser
        if ser is not None:
            try:
                ser.write(cls.STOP_SCAN)
                ser.flush()
            except Exception:
                pass

        thread = cls._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=Param.LIDAR_THREAD_JOIN_TIMEOUT)

        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass

        cls._ser = None
        cls._thread = None
        cls._stop_event = None

    @classmethod
    def _reader_loop(cls):
        while cls._stop_event is not None and not cls._stop_event.is_set():
            try:
                chunk = cls._ser.read(Param.LIDAR_THREAD_READ_SIZE)
                if chunk:
                    cls._buffer.extend(chunk)
                    cls._stats["bytes"] += len(chunk)
                    cls._parse_available_packets()

                    # A corrupted length byte must not be allowed to grow RAM
                    # forever. Preserve enough tail for the next header search.
                    if len(cls._buffer) > Param.LIDAR_MAX_BUFFER_BYTES:
                        keep = min(2048, len(cls._buffer))
                        dropped = len(cls._buffer) - keep
                        if dropped > 0:
                            cls._stats["resync_bytes"] += dropped
                            del cls._buffer[:dropped]

                cls._emit_diagnostics_if_due()

            except Exception as e:
                cls._stats["serial_errors"] += 1
                Logger.exception("LIDAR-UART", e)
                time.sleep(0.02)

    @classmethod
    def _parse_available_packets(cls):
        while True:
            idx = cls._buffer.find(cls.HEADER)

            if idx < 0:
                # Keep a trailing 0xAA because it may be the first byte of
                # an AA55 header split across serial reads.
                if len(cls._buffer) > 1:
                    dropped = len(cls._buffer) - 1
                    cls._stats["resync_bytes"] += dropped
                    del cls._buffer[:dropped]
                return

            if idx > 0:
                cls._stats["resync_bytes"] += idx
                del cls._buffer[:idx]

            if len(cls._buffer) < 10:
                return

            lsn = cls._buffer[3]
            if lsn < 1 or lsn > Param.LIDAR_MAX_SAMPLES_PER_PACKET:
                cls._stats["invalid_lsn"] += 1
                cls._stats["resync_bytes"] += 1
                del cls._buffer[0]
                continue

            configured = int(Param.LIDAR_POINT_BYTES)
            if configured in (2, 3):
                candidates = [configured]
            elif cls._detected_point_bytes in (2, 3):
                candidates = [cls._detected_point_bytes]
            else:
                # Auto detect: T-mini family can expose either 2-byte distance
                # samples or 3-byte intensity+distance samples.
                candidates = [3, 2]

            expected = cls._buffer[8] | (cls._buffer[9] << 8)
            matched = None
            need_more = False
            tried_any = False
            mismatch_preview = None

            for point_bytes in candidates:
                packet_len = 10 + lsn * point_bytes
                if len(cls._buffer) < packet_len:
                    need_more = True
                    continue

                tried_any = True
                packet = bytes(cls._buffer[:packet_len])
                calculated = cls._checksum(packet, point_bytes)
                mismatch_preview = (packet, calculated, expected)

                if calculated == expected:
                    matched = (point_bytes, packet_len, packet)
                    break

            if matched is None:
                # In auto mode, do not reject a possible 3-byte packet merely
                # because enough bytes for the shorter 2-byte form arrived.
                if need_more and not (
                    configured in (2, 3) or cls._detected_point_bytes in (2, 3)
                ):
                    return

                if not tried_any or need_more:
                    return

                cls._stats["checksum_ng"] += 1

                # CT bit0 is only the packet TYPE flag.
                # High CT bits on the zero packet carry scan-frequency data.
                ct_raw = cls._buffer[2]
                if ct_raw & 0x01:
                    cls._stats["checksum_ng_zero"] += 1
                else:
                    cls._stats["checksum_ng_normal"] += 1

                if mismatch_preview is not None:
                    packet, calculated, expected = mismatch_preview
                    cls._log_bad_packet(packet, calculated, expected)

                # Do not trust LSN / packet_len after a checksum failure.
                # Drop one byte then search for the next AA55 header.
                cls._stats["resync_bytes"] += 1
                del cls._buffer[0]
                continue

            point_bytes, packet_len, packet = matched

            if cls._detected_point_bytes is None:
                cls._detected_point_bytes = point_bytes
                Logger.log(
                    "LIDAR-UART",
                    f"sample format detected: {point_bytes} bytes/point",
                )
                print(f"[LIDAR-UART] detected {point_bytes} bytes/point")

            del cls._buffer[:packet_len]
            cls._stats["packet_ok"] += 1

            points, is_zero_packet = cls._decode_packet(packet, point_bytes)

            if is_zero_packet:
                cls._stats["zero_packet_ok"] += 1
            else:
                cls._stats["normal_packet_ok"] += 1

            cls._accept_points(points, is_zero_packet)

    @classmethod
    def _checksum(cls, packet, point_bytes):
        """
        YDLIDAR packet XOR checksum.

        IMPORTANT for T-mini Plus:
        Use the FULL raw CT byte in (LSN << 8) | CT.

        CT bit0 identifies normal/zero packet, but on the zero packet the
        upper CT bits contain scan-frequency information. Masking CT to bit0
        makes exactly the once-per-revolution zero packet fail checksum.
        """
        ct = packet[2]
        lsn = packet[3]
        fsa = packet[4] | (packet[5] << 8)
        lsa = packet[6] | (packet[7] << 8)

        check = 0x55AA
        check ^= fsa

        offset = 10

        if point_bytes == 3:
            for _ in range(lsn):
                intensity_low = packet[offset]
                distance_word = packet[offset + 1] | (packet[offset + 2] << 8)
                check ^= intensity_low
                check ^= distance_word
                offset += 3
        elif point_bytes == 2:
            for _ in range(lsn):
                distance_word = packet[offset] | (packet[offset + 1] << 8)
                check ^= distance_word
                offset += 2
        else:
            raise ValueError(f"Unsupported LIDAR_POINT_BYTES={point_bytes}")

        check ^= ((lsn << 8) | ct)
        check ^= lsa
        return check & 0xFFFF

    @classmethod
    def _decode_packet(cls, packet, point_bytes):
        ct_raw = packet[2]
        is_zero_packet = bool(ct_raw & 0x01)
        lsn = packet[3]
        fsa = packet[4] | (packet[5] << 8)
        lsa = packet[6] | (packet[7] << 8)

        first_angle = (fsa >> 1) / 64.0
        last_angle = (lsa >> 1) / 64.0
        angle_diff = last_angle - first_angle
        if angle_diff < 0:
            angle_diff += 360.0

        points = []
        offset = 10

        for i in range(lsn):
            if point_bytes == 3:
                # T-mini Plus intensity packet:
                # I(low 8bit), D(low 6bit + flags), D(high 8bit)
                distance_word = packet[offset + 1] | (packet[offset + 2] << 8)
                distance_mm = distance_word >> 2
                offset += 3
            else:
                distance_word = packet[offset] | (packet[offset + 1] << 8)
                distance_mm = distance_word / 4.0
                offset += 2

            if distance_mm <= 0:
                continue

            if lsn > 1:
                angle = first_angle + (angle_diff * i / (lsn - 1))
            else:
                angle = first_angle

            # T-mini/T-mini Plus:
            # current YDLidar-SDK deliberately skips the generic triangle
            # second-level angle correction for the T-mini family.
            angle %= 360.0

            points.append((angle, float(distance_mm) / 1000.0))

        return points, is_zero_packet

    @classmethod
    def _accept_points(cls, points, is_zero_packet):
        # The protocol marks one packet per revolution as the zero packet.
        # When it arrives, publish the previous revolution and begin the next.
        if is_zero_packet:
            if len(cls._current_scan) >= Param.LIDAR_MIN_POINTS_PER_SCAN:
                with cls._condition:
                    cls._latest_scan = list(cls._current_scan)
                    cls._latest_scan_time = time.monotonic()
                    cls._stats["scans"] += 1
                    cls._condition.notify_all()

            cls._current_scan = list(points)
            return

        cls._current_scan.extend(points)

        # Safety valve if zero packets are temporarily lost in line noise.
        if len(cls._current_scan) > Param.LIDAR_MAX_POINTS_PER_SCAN:
            with cls._condition:
                cls._latest_scan = list(cls._current_scan)
                cls._latest_scan_time = time.monotonic()
                cls._stats["scans"] += 1
                cls._condition.notify_all()
            cls._current_scan = []

    @classmethod
    def get_scan(cls, after_time=None, timeout=0.0):
        """
        Return the newest complete scan.

        after_time:
            if specified, wait until a scan captured after that monotonic time
            exists. GoalApproach uses this to guarantee LiDAR measurement after
            the motor STOP command.
        """
        deadline = time.monotonic() + max(0.0, float(timeout))

        with cls._condition:
            while True:
                now = time.monotonic()
                fresh_enough = bool(cls._latest_scan)

                if fresh_enough and after_time is not None:
                    fresh_enough = cls._latest_scan_time > float(after_time)

                if fresh_enough:
                    age = now - cls._latest_scan_time
                    if age <= Param.LIDAR_SCAN_MAX_AGE:
                        return list(cls._latest_scan)

                if now >= deadline:
                    return []

                cls._condition.wait(timeout=min(0.05, deadline - now))

    @classmethod
    def get_distance(cls, angle, scan):
        distances = []

        for point_angle, point_distance in scan:
            diff = abs(float(point_angle) - float(angle))
            diff = min(diff, 360.0 - diff)

            if diff <= 2.0 and point_distance > 0:
                distances.append(float(point_distance))

        if not distances:
            return None

        return sum(distances) / len(distances)

    @classmethod
    def get_stats(cls):
        with cls._condition:
            stats = dict(cls._stats)
            stats["latest_points"] = len(cls._latest_scan)
            stats["point_bytes"] = cls._detected_point_bytes
            stats["latest_scan_age"] = (
                None
                if cls._latest_scan_time <= 0
                else max(0.0, time.monotonic() - cls._latest_scan_time)
            )
        return stats

    @classmethod
    def _log_bad_packet(cls, packet, calculated, expected):
        now = time.monotonic()
        if now - cls._last_bad_packet_log_time < 1.0:
            return

        cls._last_bad_packet_log_time = now
        preview = packet[: min(28, len(packet))].hex(" ")
        Logger.log(
            "LIDAR-UART",
            (
                f"checksum NG calc=0x{calculated:04X} expected=0x{expected:04X} "
                f"CT=0x{packet[2]:02X} LSN={packet[3]} raw={preview}"
            ),
        )

    @classmethod
    def is_alive(cls):
        thread = cls._thread
        return bool(thread is not None and thread.is_alive())

    @classmethod
    def get_thread_info(cls):
        thread = cls._thread
        return {
            "alive": bool(thread is not None and thread.is_alive()),
            "name": None if thread is None else thread.name,
            "daemon": None if thread is None else thread.daemon,
            "serial_open": bool(cls._ser is not None and getattr(cls._ser, "is_open", False)),
            "latest_scan_time": cls._latest_scan_time,
            "detected_point_bytes": cls._detected_point_bytes,
        }

    @classmethod
    def _emit_diagnostics_if_due(cls):
        interval = float(Param.LIDAR_DIAG_LOG_INTERVAL)
        if interval <= 0:
            return

        now = time.monotonic()
        if now - cls._last_diag_time < interval:
            return

        current = cls.get_stats()
        previous = cls._last_diag_snapshot or {k: 0 for k in current}

        d_ok = current["packet_ok"] - previous.get("packet_ok", 0)
        d_zero_ok = current["zero_packet_ok"] - previous.get("zero_packet_ok", 0)
        d_ng = current["checksum_ng"] - previous.get("checksum_ng", 0)
        d_ng_zero = current["checksum_ng_zero"] - previous.get("checksum_ng_zero", 0)
        d_ng_normal = current["checksum_ng_normal"] - previous.get("checksum_ng_normal", 0)
        d_resync = current["resync_bytes"] - previous.get("resync_bytes", 0)
        d_scans = current["scans"] - previous.get("scans", 0)
        total = d_ok + d_ng
        error_rate = (100.0 * d_ng / total) if total > 0 else 0.0

        message = (
            f"{interval:.1f}s ok={d_ok} zero_ok={d_zero_ok} "
            f"checksum_ng={d_ng}(zero={d_ng_zero},normal={d_ng_normal}) "
            f"error={error_rate:.1f}% resync={d_resync} "
            f"scans={d_scans} latest_points={current['latest_points']}"
        )
        Logger.log("LIDAR-UART", message)

        if Param.LIDAR_CONSOLE_DIAG and (d_ng > 0 or d_scans == 0):
            print(f"[LIDAR-UART] {message}")

        cls._last_diag_time = now
        cls._last_diag_snapshot = current


if __name__ == "__main__":
    Logger.init()
    try:
        if not LidarReader.init():
            raise SystemExit(1)

        while True:
            scan = LidarReader.get_scan(timeout=0.5)
            print("scan points:", len(scan), "stats:", LidarReader.get_stats())
            time.sleep(1.0)

    except KeyboardInterrupt:
        pass
    finally:
        LidarReader.stop()
        Logger.stop()
