import time

from camera_thread import CameraReader
from logger import Logger
from motor import Motor
from param_zero import Param


class GoalApproach:
    """
    Simple EndToEnd camera steering + short lost-target grace.

    Normal tracking:
        - speed is always 60
        - steer = angle / 45 (dead-zone +/-5 deg)

    Lost target:
        - before any target has been seen: normal search (steer=+0.6)
        - after tracking a target: go straight for 0.25 s
        - if still lost after 0.25 s: return to normal search (steer=+0.6)

    Arrival:
        - bbox area is used only for STOP judgment
        - after an arrival STOP candidate, perform the existing recovery motion
        - after recovery, confirm that the camera can see a target
        - if the target is still invisible, perform the recovery motion once more
        - enter GoalCheck only after post-recovery camera visibility is confirmed
        - if still invisible after the retry, stay in GoalApproach and resume search
    """

    SPEED = 75
    SEARCH_STEER = 0.6
    CENTER_DEADZONE_DEG = 5.0

    # 10 fps cameraなら約2～3フレーム分。
    TARGET_LOST_GRACE_SEC = 0.25

    # ---------------------------------------------------------
    # Too-close escape (GoalApproach only)
    # ---------------------------------------------------------
    # 通常の到着判定より明らかに大きいbboxを「近すぎ」とみなす。
    # 現在の AICAM_TARGET_SIZE=10000 なら 50000 以上で発動。
    TOO_CLOSE_SIZE_RATIO = 5.0

    # スタビ付きのため逆転は使わず、180度近く旋回してから前進して
    # 元のゴール方向に対して実質的に後退する。
    TOO_CLOSE_TURN_STEER = 2.0
    TOO_CLOSE_TURN_SPEED = 70
    TOO_CLOSE_TURN_SEC = 0.90
    TOO_CLOSE_FORWARD_SPEED = 60
    TOO_CLOSE_FORWARD_SEC = 0.70
    TOO_CLOSE_SETTLE_SEC = 0.15

    # ---------------------------------------------------------
    # Arrival recovery
    # ---------------------------------------------------------
    # 最初の復帰動作は従来どおり必ず1回行う。
    # 復帰後もカメラから何も見えない場合だけ、同じ復帰動作をもう1回行う。
    RECOVERY_MAX_ATTEMPTS = 2

    # 復帰直後の1フレームだけで判定せず、短時間だけカメラを確認する。
    RECOVERY_CHECK_SEC = 0.60
    RECOVERY_CHECK_INTERVAL_SEC = 0.10
    RECOVERY_REQUIRED_SEEN_COUNT = 2

    _last_seen_time = None
    _arrival_stop_active = False
    _lost_state = None

    # Trueになるのは「復帰後にカメラでtargetが見えた」場合だけ。
    _recovery_done = False

    # GoalApp first-movement kick-start.
    _kick_start_time = None
    _kick_announced = False

    # Submission log throttling only; does not affect control timing/values.
    EVENT_LOG_INTERVAL_SEC = 0.50
    _last_event_log_time = 0.0
    _last_event_key = None

    @classmethod
    def reset(cls):
        """
        Prepare GoalApproach for a new mission.
        The kick applies only to the first moving 0.20 s.
        """
        cls._last_seen_time = None
        cls._arrival_stop_active = False
        cls._lost_state = None
        cls._recovery_done = False
        cls._kick_start_time = None
        cls._kick_announced = False
        cls._last_event_log_time = 0.0
        cls._last_event_key = None

    @classmethod
    def _log_submission_event(
        cls,
        action,
        targets=None,
        target=None,
        steer=None,
        speed=None,
        note="",
        force=False,
    ):
        """Write a compact camera/drive record for report generation."""
        now = time.monotonic()
        targets = targets or []
        event_key = (str(action), len(targets))

        if (
            not force
            and event_key == cls._last_event_key
            and now - cls._last_event_log_time < cls.EVENT_LOG_INTERVAL_SEC
        ):
            return

        cls._last_event_log_time = now
        cls._last_event_key = event_key

        fields = {
            "task": "GOALAPPROACH",
            "state": "GOALAPPROACH",
            "action": action,
            "target_count": len(targets),
            "motor_steer": steer,
            "motor_speed": speed,
            "note": note,
        }

        if target is not None:
            fields.update({
                "x": target.get("x"),
                "y": target.get("y"),
                "w": target.get("w"),
                "h": target.get("h"),
                "score": target.get("score"),
                "angle": target.get("angle"),
                "size": target.get("size"),
            })

        Logger.event("GoalApproach", "GOAL_APPROACH", **fields)

    @classmethod
    def _drive(cls, steer, normal_speed=None):
        """
        GoalApp-only same-direction kick-start.

        The normal steering value is preserved. Only the speed is temporarily
        raised to break static friction. No reverse/opposite pulse is used.
        """
        now = time.monotonic()

        if normal_speed is None:
            normal_speed = cls.SPEED

        if cls._kick_start_time is None:
            cls._kick_start_time = now

        elapsed = now - cls._kick_start_time

        if elapsed < Param.GOALAPP_START_KICK_SEC:
            speed = Param.GOALAPP_START_KICK_SPEED

            if not cls._kick_announced:
                print(
                    "GoalApproach KICK_START "
                    f"{Param.GOALAPP_START_KICK_SEC:.2f}s "
                    f"speed={speed}"
                )
                cls._kick_announced = True
        else:
            speed = normal_speed

        Motor.drive(steer, speed)
        return speed

    @classmethod
    def _set_lost_state(cls, state, message):
        """Print only when the lost-target mode changes."""
        if cls._lost_state != state:
            cls._lost_state = state
            print(message)

    @classmethod
    def _do_recovery(cls):
        """
        Existing arrival recovery motion.

        The timing and motor command are intentionally kept the same as the
        original implementation:
            wait 1.0 s -> drive straight at 40 for 0.5 s -> stop -> wait 1.0 s
        """
        time.sleep(1.0)
        Motor.drive(0, 40)
        time.sleep(0.5)
        Motor.stop()
        time.sleep(1.0)

    @classmethod
    def _target_visible_after_recovery(cls):
        """
        Check whether the camera can see a target after recovery.

        A single detection is not enough. Require consecutive detections so a
        one-frame recognition glitch does not immediately send the state to
        GoalCheck.
        """
        deadline = time.monotonic() + cls.RECOVERY_CHECK_SEC
        seen_count = 0

        while time.monotonic() < deadline:
            targets = CameraReader.get_targets(
                max_age=Param.CAMERA_DATA_MAX_AGE
            )

            if len(targets) > 0:
                seen_count += 1
                if seen_count >= cls.RECOVERY_REQUIRED_SEEN_COUNT:
                    return True
            else:
                seen_count = 0

            time.sleep(cls.RECOVERY_CHECK_INTERVAL_SEC)

        return False

    @classmethod
    def _recover_for_goal_check(cls, target, targets):
        """
        Perform arrival recovery and verify camera visibility.

        Attempt 1 is always performed, preserving the original behavior.
        Attempt 2 is performed only when the camera still sees no target after
        attempt 1.

        Returns:
            True:  post-recovery target visibility confirmed; GoalCheck may run.
            False: still no target after retry; remain in GoalApproach.
        """
        for attempt in range(1, cls.RECOVERY_MAX_ATTEMPTS + 1):
            print(
                f"GOAL RECOVERY {attempt}/{cls.RECOVERY_MAX_ATTEMPTS} START"
            )

            cls._log_submission_event(
                "RECOVERY_START",
                targets=targets if attempt == 1 else [],
                target=target if attempt == 1 else None,
                steer=0.0,
                speed=40,
                note=f"arrival recovery attempt {attempt}",
                force=True,
            )

            cls._do_recovery()

            if cls._target_visible_after_recovery():
                print(
                    f"TARGET VISIBLE AFTER RECOVERY {attempt} "
                    "-> GOAL CHECK"
                )

                cls._log_submission_event(
                    "RECOVERY_SUCCESS",
                    targets=[],
                    steer=0.0,
                    speed=0,
                    note=f"target visible after recovery attempt {attempt}",
                    force=True,
                )

                # 「復帰済み」は、復帰後にカメラ確認まで成功した時だけ成立。
                cls._recovery_done = True
                return True

            print(
                f"TARGET NOT VISIBLE AFTER RECOVERY {attempt}"
            )

            cls._log_submission_event(
                "RECOVERY_TARGET_NOT_VISIBLE",
                targets=[],
                steer=0.0,
                speed=0,
                note=f"target invisible after recovery attempt {attempt}",
                force=True,
            )

            if attempt < cls.RECOVERY_MAX_ATTEMPTS:
                print("RETRY RECOVERY")

        # 2回とも失敗した場合はGoalCheckへ進まない。
        print(
            "TARGET STILL NOT VISIBLE AFTER RECOVERY RETRY "
            "-> STAY GOALAPPROACH"
        )

        cls._log_submission_event(
            "RECOVERY_FAILED",
            targets=[],
            steer=0.0,
            speed=0,
            note="target invisible after all recovery attempts",
            force=True,
        )

        Motor.stop()

        # arrival_stop_active=True のままだと、次の run() で
        # 「target lost after STOP candidate -> keep STOP」に入り、
        # また動けなくなるため解除する。
        cls._arrival_stop_active = False

        # 次の run() では通常の探索動作へ戻す。
        cls._last_seen_time = None
        cls._lost_state = None

        # 復帰成功ではないのでFalseのままにする。
        # 後で再びSTOP候補を検出できた場合は、復帰処理を再実行できる。
        cls._recovery_done = False

        return False

    @classmethod
    def _escape_too_close(cls, target, targets, angle, size):
        """
        Escape from a ball that is already too close.

        Because the stabilizer prevents a normal reverse, rotate away from the
        detected ball first, then drive forward. Relative to the original goal
        heading this moves the CanSat backward without commanding reverse.
        """
        too_close_size = Param.AICAM_TARGET_SIZE * cls.TOO_CLOSE_SIZE_RATIO

        # Ball on left -> turn right, ball on right -> turn left.
        # If almost centered, use the normal search direction.
        if angle < -cls.CENTER_DEADZONE_DEG:
            turn_steer = abs(cls.TOO_CLOSE_TURN_STEER)
        elif angle > cls.CENTER_DEADZONE_DEG:
            turn_steer = -abs(cls.TOO_CLOSE_TURN_STEER)
        else:
            turn_steer = abs(cls.TOO_CLOSE_TURN_STEER)

        print(
            f"TOO CLOSE size={size:.0f} >= {too_close_size:.0f} "
            f"-> ESCAPE turn={turn_steer:+.2f}, then forward"
        )

        cls._log_submission_event(
            "TOO_CLOSE_ESCAPE",
            targets=targets,
            target=target,
            steer=turn_steer,
            speed=cls.TOO_CLOSE_TURN_SPEED,
            note=(
                f"size >= {too_close_size:.0f}; "
                "pivot then forward to move away"
            ),
            force=True,
        )

        Motor.stop()
        time.sleep(cls.TOO_CLOSE_SETTLE_SEC)

        # Existing Motor.drive_wide() supports +/-2 for an in-place pivot.
        Motor.drive_wide(turn_steer, cls.TOO_CLOSE_TURN_SPEED)
        time.sleep(cls.TOO_CLOSE_TURN_SEC)
        Motor.stop()
        time.sleep(cls.TOO_CLOSE_SETTLE_SEC)

        # Forward after the pivot acts as a reverse relative to the original
        # goal-facing direction. No negative motor speed is used.
        Motor.drive(0.0, cls.TOO_CLOSE_FORWARD_SPEED)
        time.sleep(cls.TOO_CLOSE_FORWARD_SEC)
        Motor.stop()
        time.sleep(cls.TOO_CLOSE_SETTLE_SEC)

        # Do not treat this as arrival. Restart camera search from the escaped
        # position instead of immediately entering the lost-target grace drive.
        cls._arrival_stop_active = False
        cls._last_seen_time = None
        cls._lost_state = None

    @classmethod
    def run(cls):
        targets = CameraReader.get_targets(max_age=Param.CAMERA_DATA_MAX_AGE)
        now = time.monotonic()

        # ---------------------------------------------------------
        # Target lost
        # ---------------------------------------------------------
        if len(targets) == 0:
            # 一度STOP距離に入った後は、見失っても再発進させない。
            # 次にtargetが見えればbboxを再評価する。
            if cls._arrival_stop_active:
                Motor.stop()
                cls._set_lost_state(
                    "arrival_stop",
                    "TARGET LOST after STOP candidate -> keep STOP",
                )
                cls._log_submission_event(
                    "KEEP_STOP_TARGET_LOST",
                    targets=targets,
                    steer=0.0,
                    speed=0,
                    note="target lost after stop candidate",
                )
                return False

            # まだ一度もtargetを見ていない場合は従来通り探索。
            if cls._last_seen_time is None:
                drive_speed = cls._drive(cls.SEARCH_STEER, cls.SPEED)
                cls._set_lost_state(
                    "search",
                    f"TARGET NOT FOUND -> SEARCH steer={cls.SEARCH_STEER:+.2f}, "
                    f"speed={drive_speed}",
                )
                cls._log_submission_event(
                    "SEARCH",
                    targets=targets,
                    steer=cls.SEARCH_STEER,
                    speed=drive_speed,
                    note="target not found",
                )
                return False

            lost_sec = now - cls._last_seen_time

            # 一瞬の検出抜けでは探索旋回へ戻さず、短時間だけ直進する。
            if lost_sec < cls.TARGET_LOST_GRACE_SEC:
                cls._drive(0.0, cls.SPEED)
                cls._set_lost_state(
                    "grace",
                    f"TARGET LOST -> STRAIGHT grace {cls.TARGET_LOST_GRACE_SEC:.2f}s",
                )
                cls._log_submission_event(
                    "STRAIGHT_GRACE",
                    targets=targets,
                    steer=0.0,
                    speed=cls.SPEED,
                    note=f"target lost {lost_sec:.3f}s",
                )
                return False

            # 猶予を超えて見失った場合だけ、従来の探索へ戻る。
            drive_speed = cls._drive(cls.SEARCH_STEER, cls.SPEED)
            cls._set_lost_state(
                "search",
                f"TARGET LOST > {cls.TARGET_LOST_GRACE_SEC:.2f}s -> SEARCH "
                f"steer={cls.SEARCH_STEER:+.2f}, speed={drive_speed}",
            )
            cls._log_submission_event(
                "SEARCH",
                targets=targets,
                steer=cls.SEARCH_STEER,
                speed=drive_speed,
                note=f"target lost {lost_sec:.3f}s",
            )
            return False

        target = max(targets, key=lambda t: t.get("size", 0), default=None)
        if target is None:
            # targetsはあるのに選択できない異常ケースも、上と同じlost処理へ寄せる。
            if (
                cls._last_seen_time is not None
                and (now - cls._last_seen_time) < cls.TARGET_LOST_GRACE_SEC
            ):
                cls._drive(0.0, cls.SPEED)
            else:
                cls._drive(cls.SEARCH_STEER, cls.SPEED)
            return False

        # Valid target reacquired.
        cls._last_seen_time = now
        cls._lost_state = None

        angle = float(target["angle"])
        size = float(target.get("size", target["w"] * target["h"]))

        # ---------------------------------------------------------
        # Too close: escape before the normal STOP judgment.
        # ---------------------------------------------------------
        too_close_size = Param.AICAM_TARGET_SIZE * cls.TOO_CLOSE_SIZE_RATIO
        if size >= too_close_size:
            cls._escape_too_close(target, targets, angle, size)
            return False

        # ---------------------------------------------------------
        # bbox area is used only for the stop judgment.
        # ---------------------------------------------------------
        if size >= Param.AICAM_TARGET_SIZE:
            cls._arrival_stop_active = True
            Motor.stop()
            cls._log_submission_event(
                "STOP_CANDIDATE",
                targets=targets,
                target=target,
                steer=0.0,
                speed=0,
                note=f"bbox size >= {Param.AICAM_TARGET_SIZE}",
                force=True,
            )
            print(
                f"STOP size={size:.0f} >= {Param.AICAM_TARGET_SIZE}, "
                f"angle={angle:.1f}"
            )

            # -------------------------------------------------
            # 転倒復帰 + 復帰後カメラ確認
            # -------------------------------------------------
            # 最初の復帰は従来どおり必ず実施。
            # 復帰後もtargetが見えなければ、もう1回だけ同じ復帰を行う。
            # それでも見えなければGoalCheckへ進まずGoalApproachに残る。
            if not cls._recovery_done:
                recovery_ok = cls._recover_for_goal_check(target, targets)
                if not recovery_ok:
                    return False

            return True

        # A valid target below the stop threshold means normal tracking resumes.
        cls._arrival_stop_active = False

        # ---------------------------------------------------------
        # Steering: same EndToEnd rule as before.
        # ---------------------------------------------------------
        if abs(angle) < cls.CENTER_DEADZONE_DEG:
            steer = 0.0
        else:
            steer = angle / 45.0

        steer = max(-1.0, min(1.0, steer))
        drive_speed = cls._drive(steer, cls.SPEED)

        cls._log_submission_event(
            "TRACK",
            targets=targets,
            target=target,
            steer=steer,
            speed=drive_speed,
            note="largest detected red-ball target",
        )

        print(
            f"angle={angle:.1f}, steer={steer:.2f}, "
            f"speed={drive_speed}, size={size:.0f}"
        )
        return False

