import importlib.util
import os
import time
from datetime import datetime
from pathlib import Path
from GoalApproach import GoalApproach
from bno055 import IMU
from camera_thread import CameraReader
from demoCode.lidar import Lidar
from logger import Logger
from motor import Motor
from param_zero import Param
from soft_uart import SoftUART
from zero_m_goal import ZeroMGoal


class Zero2Task:
    TASK = {
        "HANDSHAKE": 1,
        "WAIT_FOR_MISSION": 2,
        "MISSION_INIT": 3,
        "GOALAPPROACH": 4,
        "CHECKGOAL_AP": 5,
        "3DSCAN": 6,
        "ZERO_M_GOAL_SYNC": 7,
        "ZERO_M_GOAL": 8,
        "ROVER_GOALED": 97,
        "ERROR": 98,
        "EXIT": 99,
    }

    counter = 0
    current_task = TASK["HANDSHAKE"]
    program_exit_flag = False
    uart_message = None

    camera_started = False
    lidar_started = False
    sensors_initialized = False

    # 3D Scan -> 0 m start synchronization.
    zero_m_sync_start_time = None
    zero_m_sync_last_tx_time = None
    zero_m_sync_ready = False

    # PicoのMIS,handshake,readyはGPSゴール判定後にだけ届く。
    # それを境に、以後の終了は理由に関係なく競技上の正常終了として扱う。
    post_gps_phase_started = False
    post_gps_phase_start_time = None
    post_gps_normal_end_done = False

    # 最終保険。GoalApproach/SEARCH等が通信し続けていても無限継続させない。
    # GPS後5分でZero2側を正常終了し、Picoへ5秒間mission_endを送る。
    POST_GPS_ABSOLUTE_TIMEOUT_SEC = 300.0
    POST_GPS_END_NOTIFY_DURATION_SEC = 5.0
    POST_GPS_END_NOTIFY_INTERVAL_SEC = 0.1
    POST_GPS_TERMINAL_LOG_REPEAT_COUNT = 3

    @classmethod
    def _sync_storage(cls):
        try:
            os.sync()
        except Exception:
            pass

    @classmethod
    def _post_gps_task_name(cls):
        return next(
            (name for name, value in cls.TASK.items() if value == cls.current_task),
            str(cls.current_task),
        )

    @classmethod
    def finish_post_gps_normally(cls, reason, notify_pico=True):
        """
        GPSゴール後のあらゆる終了経路を正常終了へ統一する。

        成功/timeout/センサ例外/UART例外の違いはreasonとしてログへ残すが、
        最終taskはROVER_GOALEDとし、PicoにはMIS,mission_endを5秒間反復する。
        """
        if cls.post_gps_normal_end_done:
            cls.current_task = cls.TASK["ROVER_GOALED"]
            cls.program_exit_flag = True
            return "POST_GPS_NORMAL_END already completed"

        try:
            Motor.stop()
        except Exception:
            pass

        task_before = cls._post_gps_task_name()
        repeat_count = max(1, int(cls.POST_GPS_TERMINAL_LOG_REPEAT_COUNT))
        for index in range(repeat_count):
            Logger.log(
                "TASK",
                f"POST_GPS NORMAL END [{index + 1}/{repeat_count}] "
                f"from={task_before} reason={reason}",
            )
            Logger.event(
                "TASK",
                "POST_GPS_NORMAL_END",
                task=task_before,
                state="ROVER_GOALED",
                action="MISSION_END",
                reason=str(reason),
                note=f"terminal_copy={index + 1}/{repeat_count}",
            )
        cls._sync_storage()

        if notify_pico:
            duration = max(0.0, float(cls.POST_GPS_END_NOTIFY_DURATION_SEC))
            interval = max(0.02, float(cls.POST_GPS_END_NOTIFY_INTERVAL_SEC))
            start = time.monotonic()
            deadline = start + duration
            send_count = 0

            while time.monotonic() < deadline:
                try:
                    SoftUART.send("MIS,mission_end")
                    send_count += 1
                except Exception as exc:
                    try:
                        Logger.exception("TASK", exc)
                    except Exception:
                        pass

                remaining = deadline - time.monotonic()
                if remaining > 0:
                    time.sleep(min(interval, remaining))

            for index in range(repeat_count):
                Logger.log(
                    "TASK",
                    f"POST_GPS END NOTIFY DONE [{index + 1}/{repeat_count}] "
                    f"sent={send_count} reason={reason}",
                )
                Logger.event(
                    "TASK",
                    "POST_GPS_END_NOTIFY_DONE",
                    task=task_before,
                    state="ROVER_GOALED",
                    action="MISSION_END",
                    reason=str(reason),
                    note=(
                        f"terminal_copy={index + 1}/{repeat_count}; "
                        f"sent={send_count}"
                    ),
                )
            cls._sync_storage()

        cls.current_task = cls.TASK["ROVER_GOALED"]
        cls.program_exit_flag = True
        cls.post_gps_normal_end_done = True
        return "POST_GPS_NORMAL_END: " + str(reason)

    @classmethod
    def _post_gps_absolute_timeout_reached(cls):
        if not cls.post_gps_phase_started or cls.post_gps_phase_start_time is None:
            return False
        return (
            time.monotonic() - cls.post_gps_phase_start_time
            >= cls.POST_GPS_ABSOLUTE_TIMEOUT_SEC
        )

    @classmethod
    def task_execute(cls, packet=None):
        cls.program_exit_flag = False
        msg = ""

        if packet is not None:
            data = [d.strip() for d in packet.strip().split(",")]
            if not data or not data[0]:
                return "Invalid packet", False

            match data[0]:
                case "MIS":
                    if len(data) < 2:
                        if cls.post_gps_phase_started:
                            return cls.finish_post_gps_normally(
                                "INVALID_MIS_PACKET"
                            ), True
                        return "Invalid packet", True

                    match data[1]:
                        case "handshake":
                            # handshake packetはHANDSHAKE中だけ受理する。
                            #
                            # Picoの再送packetがZero2 RXに遅れて残っていても、
                            # WAIT_FOR_MISSION / GoalApproach / 3D Scanから
                            # HANDSHAKEへ巻き戻らないようにする。
                            if cls.current_task == cls.TASK["HANDSHAKE"]:
                                cls.counter = 0
                                if len(data) > 2:
                                    cls.uart_message = data[2]
                                    if data[2] == "ready":
                                        cls.post_gps_phase_started = True
                                        if cls.post_gps_phase_start_time is None:
                                            cls.post_gps_phase_start_time = time.monotonic()
                            else:
                                pass

                        case "conect":
                            print("未実装: conect")

                        case "start_mission":
                            # start_missionが届く時点でもPicoはGPSゴール済み。
                            # handshake readyを取りこぼしていた場合の保険として、
                            # ここでもGPS後フラグを確定する。
                            cls.post_gps_phase_started = True
                            if cls.post_gps_phase_start_time is None:
                                cls.post_gps_phase_start_time = time.monotonic()

                            # PicoはCamera/LiDAR初期化が終わるまで1秒周期で
                            # MIS,start_mission,start を再送する。
                            #
                            # 初期化には1秒以上かかるため、その再送packetがZero2側
                            # RXに残ることがある。GoalApproach開始後にそれを読むと
                            # WAIT_FOR_MISSIONへ巻き戻ってしまうので、mission開始前
                            # の状態でだけstart要求を受理する。
                            if cls.current_task in (
                                cls.TASK["HANDSHAKE"],
                                cls.TASK["WAIT_FOR_MISSION"],
                            ):
                                cls.current_task = cls.TASK["WAIT_FOR_MISSION"]
                                cls.counter = 0
                                if len(data) > 2:
                                    cls.uart_message = data[2]
                            else:
                                # 既にMISSION_INIT以降なら遅延再送として無視する。
                                pass

                        case "zero_m_goal":
                            if (
                                cls.current_task == cls.TASK["ZERO_M_GOAL_SYNC"]
                                and len(data) >= 3
                                and data[2] == "ready"
                            ):
                                cls.zero_m_sync_ready = True

                        case "mission_end":
                            cls.program_exit_flag = True

                case "IMU":
                    if len(data) >= 4:
                        IMU.update(data[1], data[2], data[3])

                case _:
                    cls.uart_message = packet

        if cls.program_exit_flag:
            if cls.post_gps_phase_started:
                return cls.finish_post_gps_normally(
                    "MISSION_END_REQUESTED"
                ), True
            Motor.stop()
            return "Mission end requested", True

        if cls._post_gps_absolute_timeout_reached():
            return cls.finish_post_gps_normally(
                "ZERO2_POST_GPS_ABSOLUTE_TIMEOUT"
            ), True

        if cls.current_task == cls.TASK["HANDSHAKE"]:
            msg = cls.handshake()
        elif cls.current_task == cls.TASK["WAIT_FOR_MISSION"]:
            msg = cls.wait_for_mission()
        elif cls.current_task == cls.TASK["MISSION_INIT"]:
            msg = cls.mission_init()
        elif cls.current_task == cls.TASK["GOALAPPROACH"]:
            msg = cls.goal_approach()
        elif cls.current_task == cls.TASK["CHECKGOAL_AP"]:
            msg = cls.checkGoalApproach()
        elif cls.current_task == cls.TASK["3DSCAN"]:
            msg = cls.lidar_scan()
        elif cls.current_task == cls.TASK["ZERO_M_GOAL_SYNC"]:
            msg = cls.zero_m_goal_sync()
        elif cls.current_task == cls.TASK["ZERO_M_GOAL"]:
            msg = cls.zero_m_goal()
        else:
            if cls.post_gps_phase_started:
                return cls.finish_post_gps_normally(
                    "UNKNOWN_ZERO2_TASK"
                ), True
            cls.current_task = cls.TASK["ERROR"]
            cls.program_exit_flag = True
            Motor.stop()
            return "ERROR", True

        return msg, cls.program_exit_flag

    @classmethod
    def handshake(cls):
        if cls.uart_message == "ready":
            cls.uart_message = None
            cls.counter = 0

    # Pico側がready送信を完全に終えるまで少し待つ
            time.sleep(0.010)

    # handshakeだけ冗長送信
            for i in range(3):
                SoftUART.send("MIS,handshake,ready_ok")
                if i < 2:
                    time.sleep(0.020)

            return "Received ready -> sent ready_ok x3"
        
        if cls.uart_message == "handshake_ok":
            cls.uart_message = None
            cls.counter = 0
            cls.current_task = cls.TASK["WAIT_FOR_MISSION"]
            return "Handshake ok -> WAIT_FOR_MISSION"

        return "Waiting for handshake from UART"

    @classmethod
    def wait_for_mission(cls):
        if cls.uart_message == "start":
            cls.uart_message = None
            cls.current_task = cls.TASK["MISSION_INIT"]
            return "Wait_for_mission -> MissionInit"

        return "Wait_for_mission"

    @classmethod
    def mission_init(cls):
        """Start Camera/LiDAR threads only after the mission start command."""
        if cls.sensors_initialized:
            cls.counter = 0
            GoalApproach.reset()
            cls.current_task = cls.TASK["GOALAPPROACH"]
            SoftUART.send("MIS,start_mission,mission_start")
            return "Sensors already initialized -> GoalApproach"

        Logger.log("TASK", "MISSION_INIT: Camera Thread初期化開始")

        try:
            if not CameraReader.init():
                raise RuntimeError("CameraReader.init() failed")
            cls.camera_started = True
            Logger.log("TASK", "MISSION_INIT: Camera Thread起動完了")

            # LiDAR is also delayed until mission start for low-power waiting.
            Logger.log("TASK", "MISSION_INIT: LiDAR Thread初期化開始")
            if Lidar.init():
                cls.lidar_started = True
                Logger.log("TASK", f"MISSION_INIT: LiDAR Thread起動完了 {Lidar.get_thread_info()}")
            else:
                # GoalApproach is camera-based, so LiDAR failure does not abort it.
                cls.lidar_started = False
                Logger.log("TASK", "WARNING: LiDAR Thread開始失敗。Camera-onlyで継続")
                print("WARNING: LiDAR unavailable; continue with Camera-only control")

            Motor.stop()
            cls.sensors_initialized = True
            cls.counter = 0
            GoalApproach.reset()
            cls.current_task = cls.TASK["GOALAPPROACH"]
            SoftUART.send("MIS,start_mission,mission_start")
            return "MissionInit -> GoalApproach"

        except Exception as e:
            Logger.exception("TASK", e)
            try:
                Motor.stop()
            except Exception:
                pass
            cls.shutdown_sensors()
            if cls.post_gps_phase_started:
                return cls.finish_post_gps_normally(
                    "MISSION_INIT_ERROR:" + str(e)
                )
            cls.current_task = cls.TASK["ERROR"]
            cls.program_exit_flag = True
            return f"MissionInit ERROR: {e}"

    @classmethod
    def goal_approach(cls):
        if GoalApproach.run():
            cls.counter += 1
            if cls.counter >= 10:
                Motor.stop()
                cls.current_task = cls.TASK["CHECKGOAL_AP"]
                cls.counter = 0
                SoftUART.send("MIS,GoalApproach,end")
                return "GoalApproachEnd->3DSCAN"
        else:
            cls.counter = 0

        return f"GoalApproach Running{cls.counter}"

    @classmethod
    def checkGoalApproach(cls):
        Motor.stop()
        cls.current_task = cls.TASK["3DSCAN"]
        return "CheckOk"

    @classmethod
    def _load_3d_scan_module(cls):
        """Load 3dScanLidar_v2.py whose filename cannot be used in a normal import."""
        module_path = Path(__file__).resolve().with_name("3dScanLidar_v2.py")
        spec = importlib.util.spec_from_file_location("cansat_3d_scan", module_path)
        if spec is None or spec.loader is None:
            raise RuntimeError(f"3D scan module could not be loaded: {module_path}")

        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    @classmethod
    def _capture_3d_scan_photo(cls, photo_path):
        """Capture exactly one saved image, retrying the same path if needed."""
        retries = max(1, int(Param.SCAN_3D_PHOTO_RETRY_COUNT))
        interval = max(0.0, float(Param.SCAN_3D_PHOTO_RETRY_INTERVAL_SEC))

        for attempt in range(1, retries + 1):
            if CameraReader.capture_image(photo_path):
                Logger.event(
                    "TASK",
                    "3DSCAN_PHOTO_OK",
                    task="3DSCAN",
                    state="3DSCAN",
                    action="CAPTURE",
                    note=f"attempt={attempt}; file={photo_path}",
                )
                return True

            Logger.log(
                "TASK",
                f"3DSCAN camera photo retry {attempt}/{retries}: {photo_path}",
            )
            if attempt < retries:
                time.sleep(interval)

        Logger.event(
            "TASK",
            "3DSCAN_PHOTO_FAILED",
            task="3DSCAN",
            state="3DSCAN",
            action="CAPTURE",
            reason="CAMERA_CAPTURE_FAILED",
            note=str(photo_path),
        )
        return False

    @classmethod
    def lidar_scan(cls):
        # 3D Scanへ入る前に必ず停止する。
        Motor.stop()

        # Release /dev/serial0 before the attached 3D scanner takes ownership.
        if cls.lidar_started or Lidar.is_alive():
            Lidar.stop()
            cls.lidar_started = False

        # PIO UART実機試験で、scan通知の連続送信とMOTが
        # MIS,scan,MOT,... のように連結する例を確認した。
        # 3回だけ十分なidle gapを入れて送る。
        for index in range(3):
            SoftUART.send("MIS,scan,start")
            if index < 2:
                time.sleep(0.020)

        scan_id = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_dir = Path(Param.SCAN_3D_OUTPUT_DIR)
        if not output_dir.is_absolute():
            output_dir = Path.cwd() / output_dir
        output_dir.mkdir(parents=True, exist_ok=True)

        # 3D scan開始時のカメラ画像は1枚だけ保存する。
        # 書き込み失敗時は同じファイル名へ再試行するため、
        # 成功した場合に残る画像は常に1枚。
        photo_path = output_dir / f"scan_{scan_id}_camera.jpg"
        photo_ok = cls._capture_3d_scan_photo(photo_path)

        scan_count = max(1, int(Param.SCAN_3D_COUNT))
        scan_results = []
        try:
            scan_module = cls._load_3d_scan_module()

            for scan_index in range(1, scan_count + 1):
                Motor.stop()
                log_path = output_dir / (
                    f"scan_{scan_id}_lidar_{scan_index:02d}.csv"
                )

                Logger.log(
                    "TASK",
                    f"3DSCAN {scan_index}/{scan_count} start: {log_path}",
                )
                Logger.event(
                    "TASK",
                    "3DSCAN_RUN_START",
                    task="3DSCAN",
                    state="3DSCAN",
                    action="SCAN",
                    note=f"index={scan_index}/{scan_count}; file={log_path}",
                )

                try:
                    scan_ok, actual_log = scan_module.main(
                        waitTime=Param.SCAN_3D_DURATION_SEC,
                        lidar_angle_offset=Param.SCAN_3D_LIDAR_ANGLE_OFFSET_DEG,
                        log_filename=str(log_path),
                    )
                except Exception as exc:
                    scan_ok = False
                    actual_log = str(log_path)
                    Logger.exception("3DSCAN", exc)

                scan_results.append(bool(scan_ok))
                Logger.event(
                    "TASK",
                    "3DSCAN_RUN_END",
                    task="3DSCAN",
                    state="3DSCAN",
                    action="SCAN",
                    reason="OK" if scan_ok else "FAILED",
                    note=(
                        f"index={scan_index}/{scan_count}; "
                        f"file={actual_log}"
                    ),
                )

                # -----------------------------
                # Picoへ生存通知
                # -----------------------------
                for index in range(3):
                    SoftUART.send("MIS,scan,alive")
                    if index < 2:
                        time.sleep(0.020)

                if scan_index < scan_count:
                    time.sleep(max(0.0, float(Param.SCAN_3D_INTER_SCAN_DELAY_SEC)))

        except Exception as exc:
            Logger.exception("3DSCAN", exc)
            # Module-load/setup failure means the remaining requested scans
            # could not be attempted. Keep the summary denominator at 2.
            while len(scan_results) < scan_count:
                scan_results.append(False)

        # scan終了も3回、間隔を空けて通知する。
        for index in range(3):
            SoftUART.send("MIS,scan,end")
            if index < 2:
                time.sleep(0.020)

        success_count = sum(1 for result in scan_results if result)
        Logger.log(
            "TASK",
            (
                f"3DSCAN finished: photo_ok={photo_ok} "
                f"scan_success={success_count}/{len(scan_results)} "
                f"scan_id={scan_id}"
            ),
        )
        Logger.event(
            "TASK",
            "3DSCAN_SEQUENCE_END",
            task="3DSCAN",
            state="3DSCAN",
            action="SCAN",
            reason="OK" if success_count > 0 else "ALL_SCAN_FAILED",
            note=(
                f"photo_ok={photo_ok}; success={success_count}/"
                f"{len(scan_results)}; scan_id={scan_id}"
            ),
        )
        cls._sync_storage()

        # スキャン失敗時でも0mゴール自体は継続する。
        # 2回取得することで、片方が失敗してももう片方を残せる。
        Motor.stop()
        cls.current_task = cls.TASK["ZERO_M_GOAL_SYNC"]
        cls.counter = 0
        cls.zero_m_sync_start_time = None
        cls.zero_m_sync_last_tx_time = None
        cls.zero_m_sync_ready = False
        return (
            f"3DSCAN photo={photo_ok} scans={success_count}/"
            f"{len(scan_results)} -> ZERO_M_GOAL_SYNC"
        )

    @classmethod
    def zero_m_goal_sync(cls):
        """
        PicoがZERO_M_GOAL受信状態へ入ったことをACKで確認する。

        Zero2:
            MIS,zero_m_goal,start  (repeat)

        Pico:
            MIS,zero_m_goal,ready

        ready確認前はMotor.stop()を繰り返し送らず、非ゼロMOTも送らない。
        """
        now = time.monotonic()

        if cls.zero_m_sync_start_time is None:
            cls.zero_m_sync_start_time = now
            cls.zero_m_sync_last_tx_time = None
            cls.zero_m_sync_ready = False

        if cls.zero_m_sync_ready:
            cls.zero_m_sync_ready = False
            cls.zero_m_sync_start_time = None
            cls.zero_m_sync_last_tx_time = None

            ZeroMGoal.reset()
            cls.current_task = cls.TASK["ZERO_M_GOAL"]
            cls.counter = 0
            return "ZERO_M_GOAL_SYNC ready -> ZERO_M_GOAL"

        if (
            cls.zero_m_sync_last_tx_time is None
            or now - cls.zero_m_sync_last_tx_time
            >= Param.ZERO_M_GOAL_SYNC_TX_INTERVAL_SEC
        ):
            SoftUART.send("MIS,zero_m_goal,start")
            cls.zero_m_sync_last_tx_time = now

        elapsed = now - cls.zero_m_sync_start_time
        if elapsed >= Param.ZERO_M_GOAL_SYNC_TIMEOUT_SEC:
            Motor.stop()
            return cls.finish_post_gps_normally(
                f"ZERO_M_GOAL_SYNC_TIMEOUT:{elapsed:.1f}s"
            )

        return f"ZERO_M_GOAL_SYNC waiting {elapsed:.1f}s"

    @classmethod
    def _log_normal_zero_m_end(cls):
        """Write redundant Zero2 task-level normal-end markers."""
        for index in range(3):
            Logger.log(
                "TASK",
                f"ZERO_M_GOAL NORMAL END [{index + 1}/3]",
            )
            Logger.event(
                "TASK",
                "ZERO_M_GOAL_NORMAL_END",
                task="ZERO_M_GOAL",
                state="ROVER_GOALED",
                action="MISSION_END",
                note=f"terminal_copy={index + 1}/3",
            )

        try:
            os.sync()
        except Exception:
            pass

    @classmethod
    def zero_m_goal(cls):
        """Run the independent 0 m goal controller."""
        try:
            if ZeroMGoal.run():
                Motor.stop()

                # _finish_post_goal() returns with state=GOAL.  A fail-safe
                # camera/controller termination returns True with state=ERROR;
                # do not mislabel that unrelated failure as a successful goal.
                final_state = None
                if ZeroMGoal.last_decision is not None:
                    final_state = ZeroMGoal.last_decision.get("state")

                if final_state == "GOAL":
                    cls._log_normal_zero_m_end()
                    cls.current_task = cls.TASK["ROVER_GOALED"]
                    cls.program_exit_flag = True
                    return "ZERO_M_GOAL NORMAL END -> ROVER_GOALED"

                # 0mそのものの成功判定ではなくても、GPS後なので競技記録は
                # 正常終了として確定させる。原因はreasonにだけ残す。
                return cls.finish_post_gps_normally(
                    "ZERO_M_GOAL_FAIL_SAFE:" + str(final_state or "ERROR")
                )
        except Exception as exc:
            Logger.exception("ZERO-M-GOAL", exc)
            try:
                ZeroMGoal.stop_repeated()
            except Exception:
                try:
                    Motor.stop()
                except Exception:
                    pass

            if cls.post_gps_phase_started:
                return cls.finish_post_gps_normally(
                    "ZERO_M_GOAL_EXCEPTION:" + str(exc)
                )

            cls.current_task = cls.TASK["ERROR"]
            cls.program_exit_flag = True
            return f"ZERO_M_GOAL ERROR: {exc}"

        decision = ZeroMGoal.last_decision
        if decision is None:
            return "ZERO_M_GOAL WAIT_CAMERA"

        return (
            "ZERO_M_GOAL "
            + str(decision.get("state"))
            + " / "
            + str(decision.get("action"))
        )

    @classmethod
    def shutdown_sensors(cls):
        try:
            Motor.stop()
        except Exception as e:
            Logger.exception("TASK", e)

        if cls.camera_started or CameraReader.is_alive():
            try:
                CameraReader.stop()
            except Exception as e:
                Logger.exception("TASK", e)
            finally:
                cls.camera_started = False

        if cls.lidar_started or Lidar.is_alive():
            try:
                Lidar.stop()
            except Exception as e:
                Logger.exception("TASK", e)
            finally:
                cls.lidar_started = False

        cls.sensors_initialized = False
