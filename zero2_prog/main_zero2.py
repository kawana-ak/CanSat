# zero2 main - EndToEnd + threaded sensors + low-power waiting

import os
import signal
import sys
import time

from camera_thread import CameraReader
from demoCode.lidar import Lidar
from logger import Logger
from motor import Motor
from param_zero import Param
from soft_uart import SoftUART
from zero2_task import Zero2Task


def shutdown_handler(signum, frame):
    message = f"終了シグナルを受信しました: {signum}"
    print(message)
    Logger.log("MAIN", message)
    try:
        Motor.stop()
    except Exception:
        pass

    # Picoからhandshake readyを受けた後なら、signal終了も正常終了として
    # 記録し、可能な限りPicoへ5秒間終了通知を返す。
    if Zero2Task.post_gps_phase_started:
        try:
            Zero2Task.finish_post_gps_normally(
                "SIGNAL_" + str(signum)
            )
        except Exception as exc:
            try:
                Logger.exception("MAIN", exc)
            except Exception:
                pass
    raise SystemExit(0)


signal.signal(signal.SIGTERM, shutdown_handler)
signal.signal(signal.SIGINT, shutdown_handler)


class Zero2Program:
    CONTROL_PERIOD = 0.1  # EndToEndと同じ約10Hz
    TASK_LOG_INTERVAL = 1.0

    # HANDSHAKE / WAIT_FOR_MISSION can continue for a very long time in ARLISS.
    # During these idle states, write the waiting message only once on state entry.
    # Repeated 100 ms control-loop iterations must not grow the log file.
    SPARSE_WAIT_MESSAGES = {
        "HANDSHAKE": "Waiting for handshake from UART",
        "WAIT_FOR_MISSION": "Wait_for_mission",
    }

    last_task_log_time = 0.0
    last_printed_msg = None
    last_task_event = None
    sparse_logged_messages = set()

    @classmethod
    def main_init(cls):
        """Boot-time initialization: keep power consumption low."""
        Logger.init()
        Logger.log("MAIN", "初期化処理を開始します")

        Logger.log("MAIN", "SoftUARTを初期化します")
        SoftUART.init()
        Logger.log("MAIN", "SoftUARTの初期化が完了しました")

        # Camera/LiDAR are intentionally NOT initialized here.
        Logger.log(
            "MAIN",
            "低電力待機状態へ移行します (Camera/LiDAR Thread未初期化)",
        )
        print("Low-power wait: Camera/LiDAR are OFF until mission start")

    @classmethod
    def main(cls):
        cls.main_init()
        Logger.log("MAIN", "メインループを開始します")

        next_control = time.monotonic()

        while True:
            try:
                now = time.monotonic()
                sleep_time = next_control - now
                if sleep_time > 0:
                    time.sleep(sleep_time)

                cycle_start = time.monotonic()

                # GoalApproach/handshake等は従来の100ms周期を維持。
                # 0 mだけは15 FPS cameraの新規frameを取りこぼしにくいよう
                # 50msでpollする。zero_m_goal.py側で同一frameは無視し、
                # 通常MOT送信自体は100ms以下にrate-limitされている。
                if Zero2Task.current_task == Zero2Task.TASK["ZERO_M_GOAL"]:
                    control_period = Param.ZERO_M_GOAL_CONTROL_PERIOD_SEC
                else:
                    control_period = cls.CONTROL_PERIOD

                next_control = max(
                    next_control + control_period,
                    cycle_start,
                )

                packet = SoftUART.read()
                if packet is not None:
                    print(packet)

                msg, exit_flag = Zero2Task.task_execute(packet)

                # Submission/control-record event log only.
                # No task state, UART packet, or motor command is changed here.
                task_name = next(
                    (name for name, value in Zero2Task.TASK.items()
                     if value == Zero2Task.current_task),
                    str(Zero2Task.current_task),
                )
                task_changed = task_name != cls.last_task_event
                if task_changed:
                    Logger.event(
                        "TASK",
                        "TASK_TRANSITION",
                        task=task_name,
                        state=task_name,
                        note=msg,
                    )

                    # Long waiting states are intentionally sparse:
                    # record the state-entry message once in the text log, then
                    # do not repeat it every control cycle / every second.
                    if task_name in cls.SPARSE_WAIT_MESSAGES and msg is not None:
                        Logger.log("TASK", f"msg: {msg}")

                    cls.last_task_event = task_name

                now = time.monotonic()
                if msg is not None and not task_changed:
                    if task_name in cls.SPARSE_WAIT_MESSAGES:
                        idle_msg = cls.SPARSE_WAIT_MESSAGES[task_name]

                        # The normal idle message is already written once when
                        # entering the state.  Only unusual / meaningful
                        # handshake messages are kept, and each distinct one
                        # is written at most once.
                        if msg != idle_msg:
                            sparse_key = (task_name, msg)
                            if sparse_key not in cls.sparse_logged_messages:
                                Logger.log("TASK", f"msg: {msg}")
                                Logger.event(
                                    "TASK",
                                    "WAIT_STATE_MESSAGE",
                                    task=task_name,
                                    state=task_name,
                                    note=msg,
                                )
                                cls.sparse_logged_messages.add(sparse_key)
                    elif now - cls.last_task_log_time >= cls.TASK_LOG_INTERVAL:
                        Logger.log("TASK", f"msg: {msg}")
                        cls.last_task_log_time = now

                if msg and msg != cls.last_printed_msg:
                    print(msg)
                    cls.last_printed_msg = msg

                if exit_flag:
                    normal_end = (
                        Zero2Task.current_task
                        == Zero2Task.TASK["ROVER_GOALED"]
                    )
                    message = (
                        "ミッション正常終了"
                        if normal_end
                        else "ミッション終了"
                    )
                    event_name = (
                        "MISSION_NORMAL_END"
                        if normal_end
                        else "MISSION_TERMINATED"
                    )
                    print(message)

                    # Write the terminal marker redundantly before SystemExit.
                    # Duplicates are intentional so a sudden power-off is less
                    # likely to erase the only terminal record.
                    for index in range(3):
                        Logger.log(
                            "MAIN",
                            f"{message} [{index + 1}/3] msg={msg}",
                        )
                        Logger.event(
                            "MAIN",
                            event_name,
                            task=task_name,
                            state=task_name,
                            action="EXIT",
                            note=f"terminal_copy={index + 1}/3; {msg}",
                        )

                    try:
                        os.sync()
                    except Exception:
                        pass

                    sys.exit(0)

            except SystemExit:
                raise

            except Exception as e:
                print(f"メインループでエラーが発生しました: {e}")
                Logger.exception("MAIN", e)
                try:
                    Motor.stop()
                except Exception:
                    pass

                if Zero2Task.post_gps_phase_started:
                    try:
                        Zero2Task.finish_post_gps_normally(
                            "MAIN_LOOP_EXCEPTION:" + str(e)
                        )
                    finally:
                        sys.exit(0)


if __name__ == "__main__":
    try:
        Zero2Program.main()

    except SystemExit:
        print("プログラムを終了します")
        Logger.log("MAIN", "SystemExitによりプログラムを終了します")

    except Exception as e:
        print(f"エラーが発生しました: {e}")
        Logger.exception("MAIN", e)
        if Zero2Task.post_gps_phase_started:
            try:
                Zero2Task.finish_post_gps_normally(
                    "TOP_LEVEL_EXCEPTION:" + str(e)
                )
            except Exception as end_exc:
                Logger.exception("MAIN", end_exc)

    finally:
        print("終了処理を開始します")
        Logger.log("MAIN", "終了処理を開始します")

        try:
            Motor.stop()
        except Exception as e:
            Logger.exception("MAIN", e)

        try:
            CameraReader.stop()
            print("Camera Threadを停止しました")
        except Exception as e:
            Logger.exception("MAIN", e)

        try:
            Lidar.stop()
            print("LiDAR Threadを停止しました")
        except Exception as e:
            Logger.exception("MAIN", e)

        for index in range(3):
            Logger.log(
                "SYSTEM",
                f"Zero2プログラムのログ記録を終了します [{index + 1}/3]",
            )

        try:
            os.sync()
        except Exception:
            pass

        print("終了処理が完了しました")
