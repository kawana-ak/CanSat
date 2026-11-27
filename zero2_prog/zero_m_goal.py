"""
0 m goal controller.

Existing GoalApproach and this 0 m controller are deliberately separate.

Mission sequence:
    GoalApproach
      -> 3D Scan
      -> ZERO_M_GOAL
           INITIAL_ESCAPE
           SEARCH
           APPROACH
           GOAL threshold
           POST_GOAL verification/correction
           FINAL STOP

Pico protocol:
    MIS,zero_m_goal,state,<STATE>
    MOT,<steer>,<speed>
    MIS,zero_m_goal,end

Safety:
    - final STOP is latched before transmission
    - final STOP is sent repeatedly
    - after latch, no non-zero MOT can be emitted
    - ordinary MOT is rate-limited independently from the 0 m camera poll rate
    - only NEW camera frames update the state machine
"""

import os
import time

from camera_thread import CameraReader
from logger import Logger
from motor import Motor
from param_zero import Param
from soft_uart import SoftUART
from zero_m_goal_logic import ZeroMGoalLogic


class ZeroMGoal:
    # After POST_GOAL has reached its terminal decision, keep transmitting the
    # explicit mission-end packet for a full five seconds.  Pico may already
    # have exited after the first packet; continuing the burst is intentional.
    END_NOTIFY_DURATION_SEC = 5.0
    END_NOTIFY_INTERVAL_SEC = 0.10
    TERMINAL_LOG_REPEAT_COUNT = 3

    _logic = None

    stop_latched = False
    last_decision = None

    _last_state_sent = None
    _last_log_time = 0.0

    _last_motor_send_time = 0.0
    _last_motor_steer = None
    _last_motor_speed = None

    _last_camera_frame_id = None
    _wait_camera_stop_sent = False
    _end_packet_sent = False

    # SEARCH v6 actuator state.
    #
    # Logic decides WHAT should happen (ROTATE / HOLD / ESCAPE / APPROACH).
    # These variables decide HOW a ROTATE is physically executed:
    # STEP -> STOP & LOOK -> STEP ...
    _search_phase = "IDLE"
    _search_phase_start_time = None
    _search_direction = 1.0
    _search_started_time = None
    _search_next_relocate_time = None

    # POST_GOAL v8 state.
    _post_goal_active = False
    _post_goal_start_time = None
    _post_goal_phase = "IDLE"
    _post_goal_phase_start_time = None
    _post_goal_last_frame_id = None
    _post_goal_scan_direction = 1.0
    _post_goal_corrections = 0
    _post_goal_selected_angle = 0.0
    _post_goal_seen_four = False

    @classmethod
    def _make_logic(cls):
        return ZeroMGoalLogic(
            min_moving_speed=Param.ZERO_M_GOAL_MIN_MOVING_SPEED,
            search_steer=Param.ZERO_M_GOAL_SEARCH_STEER,
            search_speed=Param.ZERO_M_GOAL_SEARCH_SPEED,
            escape_steer=Param.ZERO_M_GOAL_ESCAPE_STEER,
            escape_speed=Param.ZERO_M_GOAL_ESCAPE_SPEED,
            initial_escape_min_sec=Param.ZERO_M_GOAL_INITIAL_ESCAPE_MIN_SEC,
            initial_escape_max_sec=Param.ZERO_M_GOAL_INITIAL_ESCAPE_MAX_SEC,
            initial_escape_exit_bbox_size=Param.ZERO_M_GOAL_INITIAL_ESCAPE_EXIT_SIZE,
            initial_escape_trigger_bbox_size=Param.ZERO_M_GOAL_INITIAL_ESCAPE_TRIGGER_BBOX_SIZE,
            escape_turn_sec=Param.ZERO_M_GOAL_ESCAPE_TURN_SEC,
            escape_clear_min_sec=Param.ZERO_M_GOAL_ESCAPE_CLEAR_MIN_SEC,
            escape_clear_max_sec=Param.ZERO_M_GOAL_ESCAPE_CLEAR_MAX_SEC,
            escape_exit_bbox_size=Param.ZERO_M_GOAL_ESCAPE_EXIT_BBOX_SIZE,
            escape_turn_min_sec=Param.ZERO_M_GOAL_ESCAPE_TURN_MIN_SEC,
            escape_turn_disappear_min_sec=Param.ZERO_M_GOAL_ESCAPE_TURN_DISAPPEAR_MIN_SEC,
            escape_turn_max_sec=Param.ZERO_M_GOAL_ESCAPE_TURN_MAX_SEC,
            escape_turn_exit_angle_deg=Param.ZERO_M_GOAL_ESCAPE_TURN_EXIT_ANGLE_DEG,
            escape_clear_pulse_sec=Param.ZERO_M_GOAL_ESCAPE_CLEAR_PULSE_SEC,
            escape_check_settle_sec=Param.ZERO_M_GOAL_ESCAPE_CHECK_SETTLE_SEC,
            escape_missing_confirm_frames=Param.ZERO_M_GOAL_ESCAPE_MISSING_CONFIRM_FRAMES,
            escape_bbox_improve_ratio=Param.ZERO_M_GOAL_ESCAPE_BBOX_IMPROVE_RATIO,
            escape_max_attempts=Param.ZERO_M_GOAL_ESCAPE_MAX_ATTEMPTS,
            one_marker_escape_bbox_size=Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_BBOX_SIZE,
            one_marker_escape_confirm_frames=Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_CONFIRM_FRAMES,
            one_marker_escape_confirm_window_sec=Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_CONFIRM_WINDOW_SEC,
            one_marker_escape_immediate_bbox_size=Param.ZERO_M_GOAL_ONE_MARKER_ESCAPE_IMMEDIATE_BBOX_SIZE,
            geometry_confirm_grace_sec=Param.ZERO_M_GOAL_GEOMETRY_CONFIRM_GRACE_SEC,
            far_approach_bbox_size=Param.ZERO_M_GOAL_FAR_APPROACH_BBOX_SIZE,
            approach_speed=Param.ZERO_M_GOAL_APPROACH_SPEED,
            center_deadzone_deg=Param.ZERO_M_GOAL_CENTER_DEADZONE_DEG,
            steer_full_scale_deg=Param.ZERO_M_GOAL_STEER_FULL_SCALE_DEG,
            min_score=Param.ZERO_M_GOAL_MIN_SCORE,
            middle_small_ratio=Param.ZERO_M_GOAL_MIDDLE_SMALL_RATIO,
            middle_min_gap_deg=Param.ZERO_M_GOAL_MIDDLE_MIN_GAP_DEG,
            lock_confirm_frames=Param.ZERO_M_GOAL_LOCK_CONFIRM_FRAMES,
            track_max_jump_deg=Param.ZERO_M_GOAL_TRACK_MAX_JUMP_DEG,
            target_lost_grace_sec=Param.ZERO_M_GOAL_TARGET_LOST_GRACE_SEC,
            stop_bbox_size=Param.ZERO_M_GOAL_STOP_SIZE,
            stop_confirm_frames=Param.ZERO_M_GOAL_STOP_CONFIRM_FRAMES,
            stop_filter_frames=Param.ZERO_M_GOAL_STOP_FILTER_FRAMES,
            approach_timeout_sec=Param.ZERO_M_GOAL_APPROACH_TIMEOUT_SEC,
        )

    @classmethod
    def reset(cls):
        """Prepare a completely new 0 m run."""
        cls._logic = cls._make_logic()
        cls.stop_latched = False
        cls.last_decision = None

        cls._last_state_sent = None
        cls._last_log_time = 0.0

        cls._last_motor_send_time = 0.0
        cls._last_motor_steer = None
        cls._last_motor_speed = None

        cls._last_camera_frame_id = None
        cls._wait_camera_stop_sent = False
        cls._end_packet_sent = False

        cls._search_phase = "IDLE"
        cls._search_phase_start_time = None
        cls._search_direction = 1.0
        cls._search_started_time = None
        cls._search_next_relocate_time = None

        cls._post_goal_active = False
        cls._post_goal_start_time = None
        cls._post_goal_phase = "IDLE"
        cls._post_goal_phase_start_time = None
        cls._post_goal_last_frame_id = None
        cls._post_goal_scan_direction = 1.0
        cls._post_goal_corrections = 0
        cls._post_goal_selected_angle = 0.0
        cls._post_goal_seen_four = False

        Logger.log("ZERO-M-GOAL", "reset -> INITIAL_ESCAPE")
        Logger.event(
            "ZERO-M-GOAL",
            "ZERO_M_START",
            task="ZERO_M_GOAL",
            state="INITIAL_ESCAPE",
            action="START",
        )

    @classmethod
    def _ensure_logic(cls):
        if cls._logic is None:
            cls.reset()

    @classmethod
    def _send_state_if_changed(cls, state):
        if state == cls._last_state_sent:
            return

        SoftUART.send("MIS,zero_m_goal,state," + str(state))
        cls._last_state_sent = state

    @classmethod
    def _send_end_once(cls):
        if cls._end_packet_sent:
            return
        SoftUART.send("MIS,zero_m_goal,end")
        cls._end_packet_sent = True

    @classmethod
    def _sync_storage(cls):
        """Best-effort flush of Linux filesystem buffers before power-off."""
        try:
            os.sync()
        except Exception:
            # Keep mission termination independent from log-sync availability.
            pass

    @classmethod
    def _write_terminal_logs(cls, event_name, message, reason):
        """
        Write the terminal marker redundantly and ask Linux to flush it.

        Duplicate terminal records are deliberate: the recovery workflow cares
        more about having at least one durable end marker than about uniqueness.
        """
        repeat_count = max(1, int(cls.TERMINAL_LOG_REPEAT_COUNT))

        for index in range(repeat_count):
            Logger.log(
                "ZERO-M-GOAL",
                f"{message} [{index + 1}/{repeat_count}] reason={reason}",
            )
            Logger.event(
                "ZERO-M-GOAL",
                event_name,
                task="ZERO_M_GOAL",
                state="GOAL",
                action="MISSION_END",
                reason=str(reason),
                note=f"terminal_copy={index + 1}/{repeat_count}",
            )

        cls._sync_storage()

    @classmethod
    def _send_success_end_for_duration(cls, reason):
        """
        Successful 0 m terminal notification.

        After POST_GOAL finishes, send MIS,zero_m_goal,end repeatedly for five
        seconds.  The method is intentionally blocking because final STOP has
        already been latched and no further motion is allowed.
        """
        duration = max(0.0, float(cls.END_NOTIFY_DURATION_SEC))
        interval = max(0.02, float(cls.END_NOTIFY_INTERVAL_SEC))

        cls._write_terminal_logs(
            "ZERO_M_END_NOTIFY_START",
            "0m normal end notification START",
            reason,
        )

        start = time.monotonic()
        deadline = start + duration
        next_progress_log = start
        send_count = 0

        # GOAL state is sent once by _send_state_if_changed() before this
        # method.  The explicit end packet below is the redundant terminal
        # notification Pico actually uses to exit.
        while time.monotonic() < deadline:
            try:
                SoftUART.send("MIS,zero_m_goal,end")
                send_count += 1
                cls._end_packet_sent = True
            except Exception as exc:
                # Do not let a single UART exception prevent Zero2 from
                # completing.  Pico has its own normal-end timeout fallback.
                Logger.exception("ZERO-M-GOAL", exc)

            now = time.monotonic()
            if now >= next_progress_log:
                Logger.log(
                    "ZERO-M-GOAL",
                    f"0m end notify active: {now - start:.1f}/{duration:.1f}s "
                    f"sent={send_count}",
                )
                cls._sync_storage()
                next_progress_log = now + 1.0

            remaining = deadline - time.monotonic()
            if remaining > 0:
                time.sleep(min(interval, remaining))

        cls._write_terminal_logs(
            "ZERO_M_END_NOTIFY_DONE",
            f"0m normal end notification DONE sent={send_count}",
            reason,
        )
        return send_count

    @classmethod
    def _motor_command_needed(cls, steer, speed, now):
        if cls._last_motor_steer is None or cls._last_motor_speed is None:
            return True

        if int(speed) != int(cls._last_motor_speed):
            return True

        if (
            abs(float(steer) - float(cls._last_motor_steer))
            >= Param.ZERO_M_GOAL_STEER_RESEND_DELTA
        ):
            return True

        if (
            now - cls._last_motor_send_time
            >= Param.ZERO_M_GOAL_MOTOR_SEND_INTERVAL_SEC
        ):
            return True

        return False

    @classmethod
    def _drive_rate_limited(cls, steer, speed, wide=False):
        """
        Rate-limit ordinary 0 m motor traffic.

        wide=False:
            existing Motor.drive() -> angle clamp ±1

        wide=True:
            0m-only Motor.drive_wide() -> angle clamp ±2
        """
        if cls.stop_latched:
            return

        now = time.monotonic()
        if not cls._motor_command_needed(steer, speed, now):
            return

        if wide:
            Motor.drive_wide(steer, speed)
        else:
            Motor.drive(steer, speed)

        cls._last_motor_send_time = now
        cls._last_motor_steer = float(steer)
        cls._last_motor_speed = int(speed)

    @classmethod
    def _hold_stop_once(cls):
        """
        Geometry confirmation HOLD should stop the rover, but repeated identical
        MOT,0 packets are unnecessary and previously caused UART concatenation.
        """
        if cls._last_motor_speed == 0:
            return

        Motor.stop()
        cls._last_motor_send_time = time.monotonic()
        cls._last_motor_steer = 0.0
        cls._last_motor_speed = 0


    @classmethod
    def _reset_search_motion(cls, keep_direction=True):
        """
        Cancel current STEP/LOOK/RELOCATE physical phase.

        keep_direction=True:
            retain the current one-way scan direction.

        The logic layer still owns its search_direction; this actuator only
        avoids speed100 continuous motion and gives the camera stationary time.
        """
        cls._search_phase = "IDLE"
        cls._search_phase_start_time = None
        cls._search_started_time = None
        cls._search_next_relocate_time = None

        if not keep_direction:
            cls._search_direction = 1.0

    @classmethod
    def _sync_search_direction_from_decision(cls, decision):
        requested = float(decision.get("steer", 1.0))
        requested_direction = -1.0 if requested < 0 else 1.0

        # Normal SEARCH follows logic's persistent direction.
        # v6 logic no longer flips this from a far single marker.
        cls._search_direction = requested_direction

    @classmethod
    def _search_look_duration(cls, decision):
        """
        Longer stationary observation when the scene is promising.

        count=2:
            a third marker may flicker into detection.

        count=3 but geometry NG:
            allow multiple stationary inference frames before moving again.
        """
        count = int(decision.get("count", 0))
        reason = str(decision.get("reason", ""))

        interesting = (
            count == 2
            or (
                count == 3
                and (
                    "angular gaps" in reason
                    or "middle bbox" in reason
                )
            )
        )

        if interesting:
            return float(
                Param.ZERO_M_GOAL_SEARCH_INTERESTING_LOOK_SEC
            )

        return float(Param.ZERO_M_GOAL_SEARCH_LOOK_SEC)

    @classmethod
    def _start_search_step(cls, now):
        cls._search_phase = "STEP"
        cls._search_phase_start_time = now

    @classmethod
    def _start_search_look(cls, now):
        cls._search_phase = "LOOK"
        cls._search_phase_start_time = now
        cls._hold_stop_once()

    @classmethod
    def _start_search_relocate(cls, now):
        cls._search_phase = "RELOCATE"
        cls._search_phase_start_time = now

    @classmethod
    def _start_search_relocate_look(cls, now):
        cls._search_phase = "RELOCATE_LOOK"
        cls._search_phase_start_time = now
        cls._hold_stop_once()

    @classmethod
    def _search_step_and_look(cls, decision):
        """
        ZERO_M SEARCH v6.

        Instead of continuous steer=0.8/speed80:
            STEP      : 0.20s, steer=±1.0, speed=70
            STOP&LOOK : 0.35s normally, 0.50s for 2/3-marker scenes

        At 15 FPS, 0.35s stationary observation gives about five NEW
        inference opportunities.

        If SEARCH runs for 8s without lock:
            RELOCATE  : 0.35s straight, speed=70
            STOP&LOOK : 0.45s
            reverse scan direction and continue.
        """
        now = time.monotonic()
        cls._sync_search_direction_from_decision(decision)

        if cls._search_started_time is None:
            cls._search_started_time = now
            cls._search_next_relocate_time = (
                now
                + float(Param.ZERO_M_GOAL_SEARCH_RELOCATE_AFTER_SEC)
            )

        # --------------------------------------------------------
        # Long-search relocation.
        # Never start relocation while already performing one.
        # --------------------------------------------------------
        if (
            cls._search_phase not in ("RELOCATE", "RELOCATE_LOOK")
            and cls._search_next_relocate_time is not None
            and now >= cls._search_next_relocate_time
        ):
            cls._start_search_relocate(now)

        # --------------------------------------------------------
        # RELOCATE: move viewpoint straight forward a short distance.
        # --------------------------------------------------------
        if cls._search_phase == "RELOCATE":
            elapsed = now - cls._search_phase_start_time

            if elapsed < Param.ZERO_M_GOAL_SEARCH_RELOCATE_SEC:
                steer = float(Param.ZERO_M_GOAL_SEARCH_RELOCATE_STEER)
                speed = int(Param.ZERO_M_GOAL_SEARCH_RELOCATE_SPEED)

                cls._drive_rate_limited(steer, speed)
                decision["motor_steer"] = steer
                decision["motor_speed"] = speed
                decision["rotate_phase"] = "SEARCH_RELOCATE"
                return

            cls._start_search_relocate_look(now)

        # --------------------------------------------------------
        # RELOCATE_LOOK: stationary observation at the new viewpoint.
        # --------------------------------------------------------
        if cls._search_phase == "RELOCATE_LOOK":
            elapsed = now - cls._search_phase_start_time

            cls._hold_stop_once()
            decision["motor_steer"] = 0.0
            decision["motor_speed"] = 0
            decision["rotate_phase"] = "RELOCATE_LOOK"

            if elapsed < Param.ZERO_M_GOAL_SEARCH_RELOCATE_LOOK_SEC:
                return

            # New viewpoint; scan the other direction next.
            cls._search_direction *= -1.0
            if cls._logic is not None:
                cls._logic.search_direction = cls._search_direction

            cls._search_next_relocate_time = (
                now
                + float(Param.ZERO_M_GOAL_SEARCH_RELOCATE_AFTER_SEC)
            )
            cls._start_search_step(now)

        # --------------------------------------------------------
        # LOOK: motor remains stopped while fresh camera frames arrive.
        # --------------------------------------------------------
        if cls._search_phase == "LOOK":
            elapsed = now - cls._search_phase_start_time
            look_sec = cls._search_look_duration(decision)

            cls._hold_stop_once()
            decision["motor_steer"] = 0.0
            decision["motor_speed"] = 0
            decision["rotate_phase"] = "STOP_AND_LOOK"

            if elapsed < look_sec:
                return

            cls._start_search_step(now)

        # --------------------------------------------------------
        # STEP: one short same-direction pivot.
        # --------------------------------------------------------
        if cls._search_phase == "IDLE":
            cls._start_search_step(now)

        if cls._search_phase == "STEP":
            elapsed = now - cls._search_phase_start_time

            if elapsed < Param.ZERO_M_GOAL_SEARCH_STEP_SEC:
                steer = (
                    cls._search_direction
                    * abs(Param.ZERO_M_GOAL_SEARCH_STEP_STEER)
                )
                speed = int(Param.ZERO_M_GOAL_SEARCH_STEP_SPEED)

                cls._drive_rate_limited(steer, speed)
                decision["motor_steer"] = steer
                decision["motor_speed"] = speed
                decision["rotate_phase"] = "SEARCH_STEP"
                return

            cls._start_search_look(now)
            decision["motor_steer"] = 0.0
            decision["motor_speed"] = 0
            decision["rotate_phase"] = "STOP_AND_LOOK"

    @classmethod
    def _escape_turn_wide(cls, decision):
        """
        Escape TURN v6.

        v4 uses a true in-place pivot. Pico direct_motor_drive() supports
        steering up to +/-2, where the wheels counter-rotate. This avoids the
        unwanted forward arc produced by +/-1 during obstacle escape.
        """
        requested_steer = float(decision.get("steer", 1.0))
        direction = -1.0 if requested_steer < 0 else 1.0

        steer = (
            direction
            * abs(Param.ZERO_M_GOAL_ESCAPE_TURN_STEER)
        )
        speed = int(Param.ZERO_M_GOAL_ESCAPE_TURN_SPEED)

        cls._drive_rate_limited(
            steer,
            speed,
            wide=True,
        )

        decision["motor_steer"] = steer
        decision["motor_speed"] = speed
        decision["rotate_phase"] = "ESCAPE_PIVOT_TURN"


    @classmethod
    def _post_goal_filter_targets(cls, targets):
        """Use only plausible detections for the four-ball final check."""
        filtered = []

        for target in targets or []:
            try:
                score = float(target.get("score", 0.0))
                size = float(target.get("size", 0.0))
                angle = float(target.get("angle", 0.0))
            except (TypeError, ValueError):
                continue

            if score < Param.ZERO_M_GOAL_MIN_SCORE:
                continue
            if size <= 0:
                continue

            filtered.append({
                "score": score,
                "size": size,
                "angle": angle,
            })

        # If the detector emits >4 candidates, prefer the four most confident.
        filtered.sort(key=lambda item: item["score"], reverse=True)
        return filtered[:4]

    @classmethod
    def _post_goal_four_metrics(cls, targets):
        """
        Return metrics only when four valid balls are visible.

        balance_ratio = smallest bbox / largest bbox
        """
        valid = cls._post_goal_filter_targets(targets)

        if len(valid) < 4:
            return None

        sizes = [item["size"] for item in valid]
        minimum = min(sizes)
        maximum = max(sizes)

        ratio = 0.0 if maximum <= 0 else minimum / maximum
        smallest = min(valid, key=lambda item: item["size"])

        return {
            "targets": valid,
            "min_size": minimum,
            "max_size": maximum,
            "ratio": ratio,
            "smallest_angle": smallest["angle"],
            "smallest_size": smallest["size"],
        }

    @classmethod
    def _start_post_goal(cls, now, frame_id):
        """
        Existing v6 logic has already decided GOAL (bbox >= STOP threshold).

        Stop immediately, but do not latch/final-end yet.
        """
        cls._hold_stop_once()

        cls._post_goal_active = True
        cls._post_goal_start_time = now
        cls._post_goal_phase = "SCAN"
        cls._post_goal_phase_start_time = now
        cls._post_goal_last_frame_id = frame_id
        cls._post_goal_scan_direction = 1.0
        cls._post_goal_corrections = 0
        cls._post_goal_selected_angle = 0.0
        cls._post_goal_seen_four = False

        cls._send_state_if_changed("POST_GOAL")

        Logger.log(
            "ZERO-M-GOAL",
            "GOAL threshold reached -> POST_GOAL final check",
        )
        Logger.event(
            "ZERO-M-GOAL",
            "GOAL_THRESHOLD",
            task="ZERO_M_GOAL",
            state="POST_GOAL",
            action="STOP_CHECK",
            frame_id=frame_id,
            reason="goal bbox threshold reached",
        )
        print(
            "[ZERO-M-GOAL] GOAL threshold reached "
            "-> POST_GOAL final check"
        )

    @classmethod
    def _finish_post_goal(cls, reason):
        """
        Guaranteed successful terminal path.

        1) persist GOAL_CONFIRMED,
        2) latch and repeat final STOP,
        3) advertise GOAL state,
        4) transmit MIS,zero_m_goal,end continuously for five seconds,
        5) return True so Zero2 exits immediately afterward.
        """
        Logger.log("ZERO-M-GOAL", "POST_GOAL finish: " + str(reason))
        Logger.event(
            "ZERO-M-GOAL",
            "GOAL_CONFIRMED",
            task="ZERO_M_GOAL",
            state="GOAL",
            action="FINAL_STOP",
            reason=str(reason),
        )
        print("[ZERO-M-GOAL] POST_GOAL finish:", reason)

        cls.last_decision = {
            "state": "GOAL",
            "action": "STOP",
            "count": 0,
            "reason": "POST_GOAL " + str(reason),
        }

        cls._post_goal_active = False
        cls.stop_repeated()
        cls._send_state_if_changed("GOAL")

        # Persist at least one terminal marker before the five-second UART
        # window.  If power is removed during that window, the Zero2 log still
        # has an explicit normal-end record.
        cls._write_terminal_logs(
            "ZERO_M_NORMAL_END_CONFIRMED",
            "0m GOAL confirmed; final STOP latched",
            reason,
        )

        cls._send_success_end_for_duration(reason)
        return True

    @classmethod
    def _post_goal_new_frame_metrics(cls, snapshot):
        frame_id = snapshot.get("frame_id")

        if frame_id == cls._post_goal_last_frame_id:
            return None, False

        cls._post_goal_last_frame_id = frame_id
        metrics = cls._post_goal_four_metrics(snapshot.get("targets"))
        return metrics, True

    @classmethod
    def _post_goal_enter_look(cls, now, phase="LOOK"):
        cls._post_goal_phase = phase
        cls._post_goal_phase_start_time = now
        cls._hold_stop_once()

    @classmethod
    def _run_post_goal(cls, snapshot):
        """
        Bounded final correction after the existing v6 GOAL threshold.

        Flow:
            Motor2 scan -> STOP/LOOK
              -> four not visible: keep bounded scan, then finish
              -> four visible and min/max >= 0.80: finish
              -> four visible but unbalanced:
                   align Motor2 toward smallest bbox
                   short forward speed60
                   STOP/LOOK
                   re-evaluate
              -> max 2 corrections or timeout: finish

        True means mission is completely finished.
        """
        now = time.monotonic()
        total_elapsed = now - cls._post_goal_start_time

        # Absolute guarantee: POST_GOAL can never run forever.
        if total_elapsed >= Param.ZERO_M_GOAL_POST_TIMEOUT_SEC:
            return cls._finish_post_goal(
                f"absolute timeout {total_elapsed:.2f}s"
            )

        # Camera geometry is trusted only while physically stopped.
        # Never reset ALIGN/FORWARD timers from frames captured during motion.
        stationary_phase = cls._post_goal_phase in (
            "LOOK",
            "ALIGN_LOOK",
            "CORRECTION_LOOK",
        )

        metrics = None
        is_new_frame = False

        if stationary_phase:
            metrics, is_new_frame = cls._post_goal_new_frame_metrics(
                snapshot
            )

        if is_new_frame and metrics is not None:
            cls._post_goal_seen_four = True
            ratio = metrics["ratio"]

            cls.last_decision = {
                "state": "POST_GOAL",
                "action": "CHECK4",
                "count": 4,
                "bbox_ratio": ratio,
                "min_bbox": metrics["min_size"],
                "max_bbox": metrics["max_size"],
                "target_angle": metrics["smallest_angle"],
                "target_size": metrics["smallest_size"],
                "reason": "four-ball stationary post-goal balance check",
            }

            print(
                "[ZERO-M-GOAL] POST_GOAL 4 balls "
                f"ratio={ratio:.3f} "
                f"min={metrics['min_size']:.0f} "
                f"max={metrics['max_size']:.0f} "
                f"small_angle={metrics['smallest_angle']:.1f}"
            )

            if ratio >= Param.ZERO_M_GOAL_POST_BBOX_RATIO_OK:
                return cls._finish_post_goal(
                    f"bbox ratio {ratio:.3f} >= "
                    f"{Param.ZERO_M_GOAL_POST_BBOX_RATIO_OK:.2f}"
                )

            if cls._post_goal_corrections >= Param.ZERO_M_GOAL_POST_MAX_CORRECTIONS:
                return cls._finish_post_goal(
                    f"correction limit reached ratio={ratio:.3f}"
                )

            cls._post_goal_selected_angle = metrics["smallest_angle"]

            if (
                abs(cls._post_goal_selected_angle)
                > Param.ZERO_M_GOAL_POST_ALIGN_DEADZONE_DEG
            ):
                cls._post_goal_phase = "ALIGN"
            else:
                cls._post_goal_phase = "FORWARD"

            cls._post_goal_phase_start_time = now

        # If four balls never become visible, finish anyway.
        if (
            not cls._post_goal_seen_four
            and total_elapsed >= Param.ZERO_M_GOAL_POST_FIND4_TIMEOUT_SEC
        ):
            return cls._finish_post_goal(
                "4 balls not visible within bounded scan"
            )

        # --------------------------------------------------------
        # SCAN: Motor2 same-direction in-place turn.
        # --------------------------------------------------------
        if cls._post_goal_phase == "SCAN":
            elapsed = now - cls._post_goal_phase_start_time

            if elapsed < Param.ZERO_M_GOAL_POST_SCAN_PULSE_SEC:
                steer = (
                    cls._post_goal_scan_direction
                    * abs(Param.ZERO_M_GOAL_POST_SCAN_STEER)
                )
                speed = int(Param.ZERO_M_GOAL_POST_SCAN_SPEED)

                cls._drive_rate_limited(
                    steer,
                    speed,
                    wide=True,
                )

                cls.last_decision = {
                    "state": "POST_GOAL",
                    "action": "SCAN",
                    "count": len(snapshot.get("targets") or []),
                    "motor_steer": steer,
                    "motor_speed": speed,
                    "rotate_phase": "POST_SCAN_MOTOR2",
                    "reason": "post-goal in-place scan",
                }
                return False

            cls._post_goal_enter_look(now, "LOOK")
            return False

        # --------------------------------------------------------
        # LOOK: completely stationary; scan again after look time.
        # --------------------------------------------------------
        if cls._post_goal_phase == "LOOK":
            cls._hold_stop_once()

            elapsed = now - cls._post_goal_phase_start_time
            if elapsed >= Param.ZERO_M_GOAL_POST_SCAN_LOOK_SEC:
                cls._post_goal_phase = "SCAN"
                cls._post_goal_phase_start_time = now

            return False

        # --------------------------------------------------------
        # ALIGN: turn in place toward smallest/farthest bbox.
        # --------------------------------------------------------
        if cls._post_goal_phase == "ALIGN":
            elapsed = now - cls._post_goal_phase_start_time

            if elapsed < Param.ZERO_M_GOAL_POST_ALIGN_SEC:
                direction = (
                    -1.0
                    if cls._post_goal_selected_angle < 0
                    else 1.0
                )
                steer = (
                    direction
                    * abs(Param.ZERO_M_GOAL_POST_ALIGN_STEER)
                )
                speed = int(Param.ZERO_M_GOAL_POST_ALIGN_SPEED)

                cls._drive_rate_limited(
                    steer,
                    speed,
                    wide=True,
                )

                cls.last_decision = {
                    "state": "POST_GOAL",
                    "action": "ALIGN",
                    "count": 4,
                    "target_angle": cls._post_goal_selected_angle,
                    "motor_steer": steer,
                    "motor_speed": speed,
                    "rotate_phase": "POST_ALIGN_MOTOR2",
                    "reason": "turn toward smallest/farthest bbox",
                }
                return False

            # After alignment, stop and use a new camera frame before deciding.
            cls._post_goal_phase = "ALIGN_LOOK"
            cls._post_goal_phase_start_time = now
            cls._hold_stop_once()
            return False

        if cls._post_goal_phase == "ALIGN_LOOK":
            cls._hold_stop_once()
            elapsed = now - cls._post_goal_phase_start_time

            if elapsed >= Param.ZERO_M_GOAL_POST_CORRECTION_LOOK_SEC:
                # Move forward only after the turn has settled.
                cls._post_goal_phase = "FORWARD"
                cls._post_goal_phase_start_time = now

            return False

        # --------------------------------------------------------
        # FORWARD: tiny speed60 motion toward the selected far side.
        # --------------------------------------------------------
        if cls._post_goal_phase == "FORWARD":
            elapsed = now - cls._post_goal_phase_start_time

            if elapsed < Param.ZERO_M_GOAL_POST_FORWARD_SEC:
                cls._drive_rate_limited(
                    0.0,
                    Param.ZERO_M_GOAL_POST_FORWARD_SPEED,
                    wide=False,
                )

                cls.last_decision = {
                    "state": "POST_GOAL",
                    "action": "FORWARD",
                    "count": 4,
                    "target_angle": cls._post_goal_selected_angle,
                    "motor_steer": 0.0,
                    "motor_speed": int(
                        Param.ZERO_M_GOAL_POST_FORWARD_SPEED
                    ),
                    "rotate_phase": "POST_FORWARD",
                    "reason": "small correction toward far/small side",
                }
                return False

            cls._post_goal_corrections += 1
            cls._post_goal_phase = "CORRECTION_LOOK"
            cls._post_goal_phase_start_time = now
            cls._hold_stop_once()
            return False

        # --------------------------------------------------------
        # CORRECTION_LOOK: stationary re-check after one correction.
        # If no four-ball frame appears, return to bounded scan.
        # --------------------------------------------------------
        if cls._post_goal_phase == "CORRECTION_LOOK":
            cls._hold_stop_once()
            elapsed = now - cls._post_goal_phase_start_time

            if elapsed >= Param.ZERO_M_GOAL_POST_CORRECTION_LOOK_SEC:
                if (
                    cls._post_goal_corrections
                    >= Param.ZERO_M_GOAL_POST_MAX_CORRECTIONS
                ):
                    return cls._finish_post_goal(
                        "correction count exhausted"
                    )

                cls._post_goal_phase = "SCAN"
                cls._post_goal_phase_start_time = now

            return False

        return cls._finish_post_goal(
            "unknown post-goal phase " + str(cls._post_goal_phase)
        )

    @classmethod
    def stop_repeated(cls):
        """
        Final 0 m STOP.

        Latch FIRST, then send STOP packets with no file I/O between packets.
        """
        if cls.stop_latched:
            return

        cls.stop_latched = True
        cls._last_motor_speed = 0
        cls._last_motor_steer = 0.0

        repeat_count = max(1, int(Param.ZERO_M_GOAL_STOP_REPEAT_COUNT))
        interval = max(
            0.0,
            float(Param.ZERO_M_GOAL_STOP_REPEAT_INTERVAL_SEC),
        )

        for index in range(repeat_count):
            SoftUART.send("MOT,0.00,0")
            if index + 1 < repeat_count and interval > 0:
                time.sleep(interval)

        Logger.log(
            "ZERO-M-GOAL",
            f"STOP latched and sent {repeat_count} times",
        )

    @classmethod
    def _fail_safe_end(cls, reason):
        """
        Camera failure / unexpected controller error:
        STOP immediately, notify Pico, and finish the Zero2 mission safely.
        """
        Logger.log("ZERO-M-GOAL", "FAIL SAFE: " + str(reason))
        Logger.event(
            "ZERO-M-GOAL",
            "FAIL_SAFE",
            task="ZERO_M_GOAL",
            state="ERROR",
            action="FINAL_STOP",
            reason=str(reason),
        )
        print("[ZERO-M-GOAL] FAIL SAFE:", reason)

        cls.stop_repeated()
        cls._send_state_if_changed("ERROR")
        cls._send_end_once()

        cls.last_decision = {
            "state": "ERROR",
            "action": "STOP",
            "count": 0,
            "reason": str(reason),
        }
        return True

    @classmethod
    def _log_decision(cls, decision, snapshot=None):
        now = time.monotonic()
        if now - cls._last_log_time < Param.ZERO_M_GOAL_LOG_INTERVAL_SEC:
            return

        cls._last_log_time = now

        fields = [
            f"state={decision.get('state')}",
            f"action={decision.get('action')}",
            f"count={decision.get('count')}",
        ]

        for key in (
            "target_angle",
            "target_size",
            "filtered_size",
            "middle_ratio",
            "bbox_ratio",
            "reference_size",
            "escape_phase",
            "escape_attempt",
            "escape_result",
            "escape_missing_frames",
            "min_bbox",
            "max_bbox",
            "motor_steer",
            "motor_speed",
            "rotate_phase",
        ):
            value = decision.get(key)
            if value is not None:
                if isinstance(value, float):
                    fields.append(f"{key}={value:.2f}")
                else:
                    fields.append(f"{key}={value}")

        fields.append("reason=" + str(decision.get("reason")))
        message = " ".join(fields)
        print("[ZERO-M-GOAL]", message)
        Logger.log("ZERO-M-GOAL", message)

        # Structured submission log. It mirrors values already computed by the
        # controller and therefore does not change any steering/state decision.
        snapshot = snapshot or {}
        targets = snapshot.get("targets") or []
        target_angle = decision.get("target_angle")
        selected = None

        if targets:
            if target_angle is not None:
                try:
                    selected = min(
                        targets,
                        key=lambda item: abs(float(item.get("angle", 0.0)) - float(target_angle)),
                    )
                except (TypeError, ValueError):
                    selected = None
            if selected is None:
                selected = max(targets, key=lambda item: item.get("size", 0))

        event_fields = {
            "task": "ZERO_M_GOAL",
            "state": decision.get("state"),
            "action": decision.get("action"),
            "frame_id": snapshot.get("frame_id"),
            "target_count": len(targets) if snapshot else decision.get("count"),
            "motor_steer": decision.get("motor_steer"),
            "motor_speed": decision.get("motor_speed"),
            "reason": decision.get("reason"),
            "note": decision.get("rotate_phase"),
            "decision_count": decision.get("count"),
            "target_angle_logic": decision.get("target_angle"),
            "target_size_logic": decision.get("target_size"),
            "filtered_size": decision.get("filtered_size"),
            "middle_ratio": decision.get("middle_ratio"),
            "bbox_ratio": decision.get("bbox_ratio"),
            "reference_size": decision.get("reference_size"),
            "escape_phase": decision.get("escape_phase"),
            "escape_attempt": decision.get("escape_attempt"),
            "escape_result": decision.get("escape_result"),
            "min_bbox": decision.get("min_bbox"),
            "max_bbox": decision.get("max_bbox"),
            "targets": targets,
        }

        if selected is not None:
            event_fields.update({
                "x": selected.get("x"),
                "y": selected.get("y"),
                "w": selected.get("w"),
                "h": selected.get("h"),
                "score": selected.get("score"),
                "angle": selected.get("angle"),
                "size": selected.get("size"),
            })

        Logger.event("ZERO-M-GOAL", "ZERO_M_DECISION", **event_fields)

    @classmethod
    def run(cls):
        """
        Run one Zero2 0 m task tick.

        True  -> final STOP/mission end
        False -> still running

        The state machine itself updates only on a NEW AI camera frame.
        """
        cls._ensure_logic()

        if cls.stop_latched:
            cls._send_end_once()
            return True

        if not CameraReader.is_alive():
            if not CameraReader.start():
                return cls._fail_safe_end("camera thread unavailable")

        snapshot = CameraReader.get_snapshot()
        updated = snapshot["updated"]
        age = snapshot["age"]
        frame_id = snapshot["frame_id"]

        # Camera thread may need one frame after initialization/restart.
        if updated <= 0 or age is None:
            cls._send_state_if_changed("WAIT_CAMERA")
            cls._hold_stop_once()
            return False

        # Do not drive blind if camera production itself has stalled.
        if age > Param.CAMERA_DATA_MAX_AGE:
            return cls._fail_safe_end(
                f"camera data stale age={age:.3f}s "
                f"> {Param.CAMERA_DATA_MAX_AGE:.3f}s"
            )

        # POST_GOAL motor timing must progress on every 50ms task tick.
        # Camera-based balance evaluation itself still uses only NEW frames.
        if cls._post_goal_active:
            return cls._run_post_goal(snapshot)

        # main loop is intentionally faster than 15 FPS. Ignore duplicate frames
        # so LOCK_CONFIRM_FRAMES means actual inference frames, not task ticks.
        if frame_id == cls._last_camera_frame_id:
            return False

        cls._last_camera_frame_id = frame_id
        cls._wait_camera_stop_sent = False

        decision = cls._logic.update(snapshot["targets"])
        cls.last_decision = decision
        action = decision["action"]

        # v8:
        # The existing v6 GOAL threshold is unchanged.
        # Stop immediately, then perform a short bounded POST_GOAL check.
        # Final latched STOP x3 / mission end happen only after POST_GOAL.
        if action == "STOP":
            cls._hold_stop_once()
            cls._log_decision(decision, snapshot)
            cls._start_post_goal(
                time.monotonic(),
                frame_id,
            )
            return False

        cls._send_state_if_changed(decision["state"])

        if action == "HOLD":
            cls._reset_search_motion()
            cls._hold_stop_once()
            decision["motor_steer"] = 0.0
            decision["motor_speed"] = 0
            cls._log_decision(decision, snapshot)
            return False

        if action == "ROTATE":
            cls._search_step_and_look(decision)
            cls._log_decision(decision, snapshot)
            return False

        if action == "ESCAPE":
            cls._reset_search_motion()

            escape_phase = decision.get("escape_phase")
            if escape_phase == "TURN":
                cls._escape_turn_wide(decision)
            elif escape_phase == "CHECK":
                # CHECK must be physically stationary.  A normal drive(0, 0)
                # is avoided here so the explicit STOP path is used.
                cls._hold_stop_once()
                decision["motor_steer"] = 0.0
                decision["motor_speed"] = 0
            else:
                # CLEAR_PULSE: short straight translation only.
                cls._drive_rate_limited(
                    decision.get("steer", 0.0),
                    decision.get("speed", 0),
                )
                decision["motor_steer"] = decision.get("steer", 0.0)
                decision["motor_speed"] = decision.get("speed", 0)

            cls._log_decision(decision, snapshot)
            return False

        if action in ("APPROACH", "STRAIGHT_GRACE"):
            cls._reset_search_motion()
            cls._drive_rate_limited(
                decision.get("steer", 0.0),
                decision.get("speed", 0),
            )
            decision["motor_steer"] = decision.get("steer", 0.0)
            decision["motor_speed"] = decision.get("speed", 0)
            cls._log_decision(decision, snapshot)
            return False

        return cls._fail_safe_end(
            "unknown action " + str(action)
        )


if __name__ == "__main__":
    print("zero_m_goal.py is the 0 m controller module.")
    print("Run the mission through main_zero2.py; do not execute this file alone.")