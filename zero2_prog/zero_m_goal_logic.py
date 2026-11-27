"""Standalone camera-bbox control logic for the ZERO_M_GOAL program.

This module intentionally has no Raspberry Pi / camera / motor imports so the
state machine can be tested on a PC with synthetic detections.

Expected target dictionary fields:
    angle : horizontal target angle [deg], + = right, - = left
    w, h  : bounding-box width / height [pixel]
    size  : bounding-box area [pixel^2] (optional; w*h is used as fallback)
    score : detector confidence (optional)
"""

from collections import deque
from statistics import median
import time


class ZeroMGoalLogic:
    INITIAL_ESCAPE = "INITIAL_ESCAPE"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    GOAL = "GOAL"

    def __init__(
        self,
        *,
        min_moving_speed=60,
        search_steer=0.65,
        search_speed=60,
        escape_steer=1.0,
        escape_speed=60,
        initial_escape_min_sec=0.30,
        initial_escape_max_sec=1.20,
        initial_escape_exit_bbox_size=18000.0,
        initial_escape_trigger_bbox_size=18000.0,
        escape_turn_sec=0.35,
        escape_clear_min_sec=0.60,
        escape_clear_max_sec=1.20,
        escape_exit_bbox_size=18000.0,
        escape_turn_min_sec=0.20,
        escape_turn_disappear_min_sec=0.35,
        escape_turn_max_sec=0.70,
        escape_turn_exit_angle_deg=25.0,
        escape_clear_pulse_sec=0.20,
        escape_check_settle_sec=0.20,
        escape_missing_confirm_frames=3,
        escape_bbox_improve_ratio=0.90,
        escape_max_attempts=3,
        one_marker_escape_bbox_size=18000.0,
        one_marker_escape_confirm_frames=2,
        one_marker_escape_confirm_window_sec=0.40,
        one_marker_escape_immediate_bbox_size=80000.0,
        geometry_confirm_grace_sec=0.35,
        far_approach_bbox_size=14000.0,
        approach_speed=60,
        center_deadzone_deg=4.0,
        steer_full_scale_deg=35.0,
        min_score=0.50,
        middle_small_ratio=0.82,
        middle_min_gap_deg=6.0,
        lock_confirm_frames=3,
        track_max_jump_deg=20.0,
        target_lost_grace_sec=0.35,
        stop_bbox_size=18000.0,
        stop_confirm_frames=1,
        stop_filter_frames=1,
        approach_timeout_sec=8.0,
    ):
        self.min_moving_speed = max(1, int(min_moving_speed))

        self.search_steer = float(search_steer)
        self.search_speed = self._moving_speed(search_speed)
        self.escape_steer = float(escape_steer)
        self.escape_speed = self._moving_speed(escape_speed)

        self.initial_escape_min_sec = max(0.0, float(initial_escape_min_sec))
        self.initial_escape_max_sec = max(
            self.initial_escape_min_sec,
            float(initial_escape_max_sec),
        )
        self.initial_escape_exit_bbox_size = max(
            0.0,
            float(initial_escape_exit_bbox_size),
        )

        # Escape v3 compatibility / active closed-loop settings.
        self.initial_escape_trigger_bbox_size = max(
            0.0,
            float(initial_escape_trigger_bbox_size),
        )
        self.escape_turn_sec = max(0.0, float(escape_turn_sec))
        self.escape_clear_min_sec = max(0.0, float(escape_clear_min_sec))
        self.escape_clear_max_sec = max(
            self.escape_clear_min_sec,
            float(escape_clear_max_sec),
        )
        self.escape_exit_bbox_size = max(0.0, float(escape_exit_bbox_size))
        self.escape_turn_min_sec = max(0.0, float(escape_turn_min_sec))
        self.escape_turn_disappear_min_sec = max(
            self.escape_turn_min_sec,
            float(escape_turn_disappear_min_sec),
        )
        self.escape_turn_max_sec = max(
            self.escape_turn_disappear_min_sec,
            float(escape_turn_max_sec),
        )
        self.escape_turn_exit_angle_deg = max(
            0.0,
            float(escape_turn_exit_angle_deg),
        )
        self.escape_clear_pulse_sec = max(0.0, float(escape_clear_pulse_sec))
        self.escape_check_settle_sec = max(0.0, float(escape_check_settle_sec))
        self.escape_missing_confirm_frames = max(
            1,
            int(escape_missing_confirm_frames),
        )
        self.escape_bbox_improve_ratio = max(
            0.0,
            float(escape_bbox_improve_ratio),
        )
        self.escape_max_attempts = max(1, int(escape_max_attempts))

        self.one_marker_escape_bbox_size = max(
            0.0,
            float(one_marker_escape_bbox_size),
        )
        self.one_marker_escape_confirm_frames = max(
            1,
            int(one_marker_escape_confirm_frames),
        )
        self.one_marker_escape_confirm_window_sec = max(
            0.0,
            float(one_marker_escape_confirm_window_sec),
        )
        self.one_marker_escape_immediate_bbox_size = max(
            0.0,
            float(one_marker_escape_immediate_bbox_size),
        )
        self.geometry_confirm_grace_sec = max(
            0.0,
            float(geometry_confirm_grace_sec),
        )

        # Only added behavior: if every visible marker is far enough that
        # even the largest bbox is at/below this threshold, approach that
        # largest (nearest-looking) marker.  State remains SEARCH, so once
        # the threshold is exceeded the original search logic resumes.
        self.far_approach_bbox_size = max(
            0.0,
            float(far_approach_bbox_size),
        )

        self.approach_speed = self._moving_speed(approach_speed)
        self.center_deadzone_deg = float(center_deadzone_deg)
        self.steer_full_scale_deg = max(1.0, float(steer_full_scale_deg))
        self.min_score = float(min_score)

        self.middle_small_ratio = float(middle_small_ratio)
        self.middle_min_gap_deg = float(middle_min_gap_deg)
        self.lock_confirm_frames = max(1, int(lock_confirm_frames))

        self.track_max_jump_deg = float(track_max_jump_deg)
        self.target_lost_grace_sec = float(target_lost_grace_sec)

        self.stop_bbox_size = float(stop_bbox_size)
        self.stop_confirm_frames = max(1, int(stop_confirm_frames))
        self.stop_filter_frames = max(1, int(stop_filter_frames))
        self.approach_timeout_sec = float(approach_timeout_sec)

        self.reset()

    def _moving_speed(self, speed):
        speed = int(speed)
        if speed <= 0:
            return 0
        return max(self.min_moving_speed, min(100, speed))

    def reset(self):
        self.state = self.INITIAL_ESCAPE

        # Escape v3 state.
        self.escape_active = False
        self.escape_start_time = None
        self.escape_phase = None
        self.escape_phase_start_time = None
        self.escape_steer_locked = None
        self.escape_origin = None
        self.escape_reference_size = None
        self.escape_attempts = 0
        self.escape_missing_frames = 0
        self.search_direction = 1.0

        self.good_geometry_frames = 0
        self.good_geometry_last_time = None
        self.one_marker_near_times = deque()
        self.one_marker_near_frames = 0

        self.stop_frames = 0
        self.locked_angle = None
        self.last_seen_time = None
        self.approach_start_time = None
        self.size_history = deque(maxlen=self.stop_filter_frames)

    @staticmethod
    def _target_size(target):
        try:
            size = float(target.get("size", 0.0))
        except (TypeError, ValueError):
            size = 0.0

        if size > 0:
            return size

        try:
            return max(0.0, float(target.get("w", 0.0))) * max(
                0.0,
                float(target.get("h", 0.0)),
            )
        except (TypeError, ValueError):
            return 0.0

    def _normalize_targets(self, targets):
        valid = []
        for target in targets or []:
            try:
                angle = float(target["angle"])
            except (KeyError, TypeError, ValueError):
                continue

            size = self._target_size(target)
            if size <= 0:
                continue

            try:
                score = float(target.get("score", 1.0))
            except (TypeError, ValueError):
                score = 0.0

            if score < self.min_score:
                continue

            item = dict(target)
            item["angle"] = angle
            item["size"] = size
            item["score"] = score
            valid.append(item)

        return valid

    def _steer_to_angle(self, angle):
        angle = float(angle)
        if abs(angle) <= self.center_deadzone_deg:
            return 0.0
        return max(-1.0, min(1.0, angle / self.steer_full_scale_deg))

    def _rotate(self, count, reason, **extra):
        steer = abs(self.search_steer) * self.search_direction
        return {
            "state": self.state,
            "action": "ROTATE",
            "steer": steer,
            "speed": self.search_speed,
            "count": count,
            "reason": reason,
            **extra,
        }

    def _choose_escape_steer(self, target, all_targets=None):
        angle = float(target["angle"])

        if angle > self.center_deadzone_deg:
            return -abs(self.escape_steer)
        if angle < -self.center_deadzone_deg:
            return abs(self.escape_steer)

        others = [
            t
            for t in (all_targets or [])
            if t is not target and abs(float(t["angle"]) - angle) > 1e-6
        ]
        left = [t for t in others if float(t["angle"]) < angle]
        right = [t for t in others if float(t["angle"]) > angle]

        left_gap = angle - max(
            (float(t["angle"]) for t in left),
            default=angle,
        )
        right_gap = min(
            (float(t["angle"]) for t in right),
            default=angle,
        ) - angle

        if left and right:
            if left_gap > right_gap:
                return -abs(self.escape_steer)
            if right_gap > left_gap:
                return abs(self.escape_steer)

        return abs(self.escape_steer) * self.search_direction

    def _start_escape(self, target, all_targets, now, origin):
        steer = self._choose_escape_steer(target, all_targets)

        self.escape_active = True
        self.escape_start_time = now
        self.escape_phase = "TURN"
        self.escape_phase_start_time = now
        self.escape_steer_locked = steer
        self.escape_origin = str(origin)
        self.escape_reference_size = float(target["size"])
        self.escape_attempts = 1
        self.escape_missing_frames = 0
        self.search_direction = -1.0 if steer < 0 else 1.0

    def _cancel_escape(self):
        self.escape_active = False
        self.escape_start_time = None
        self.escape_phase = None
        self.escape_phase_start_time = None
        self.escape_steer_locked = None
        self.escape_origin = None
        self.escape_reference_size = None
        self.escape_attempts = 0
        self.escape_missing_frames = 0

    @staticmethod
    def _nearest_target(targets):
        return max(targets, key=lambda target: target["size"], default=None)

    def _clear_tracking(self):
        self.locked_angle = None
        self.last_seen_time = None
        self.approach_start_time = None
        self.stop_frames = 0
        self.size_history.clear()

    def _finish_escape(self, targets, now, reason):
        origin = self.escape_origin
        self._cancel_escape()

        if self.state == self.INITIAL_ESCAPE:
            self.state = self.SEARCH
            self.good_geometry_frames = 0

        decision = self._search_update(
            targets,
            now,
            _escape_just_finished=origin,
        )
        decision["escape_result"] = reason
        return decision

    def _escape_update(self, targets, now):
        if not self.escape_active:
            raise RuntimeError("escape update called while inactive")

        count = len(targets)
        nearest = self._nearest_target(targets)
        nearest_size = None if nearest is None else float(nearest["size"])
        nearest_angle = None if nearest is None else float(nearest["angle"])
        phase = self.escape_phase or "TURN"
        phase_elapsed = now - self.escape_phase_start_time

        if phase == "TURN":
            angle_clear = (
                nearest is not None
                and abs(nearest_angle) >= self.escape_turn_exit_angle_deg
            )
            disappeared_after_min = (
                nearest is None
                and phase_elapsed >= self.escape_turn_disappear_min_sec
            )
            angle_clear_after_min = (
                angle_clear and phase_elapsed >= self.escape_turn_min_sec
            )
            timed_out = phase_elapsed >= self.escape_turn_max_sec

            if not (disappeared_after_min or angle_clear_after_min or timed_out):
                return {
                    "state": self.state,
                    "action": "ESCAPE",
                    "steer": self.escape_steer_locked,
                    "speed": self.escape_speed,
                    "count": count,
                    "reason": (
                        f"{self.escape_origin} escape TURN attempt="
                        f"{self.escape_attempts}/{self.escape_max_attempts} "
                        f"t={phase_elapsed:.2f}s angle="
                        f"{nearest_angle if nearest_angle is not None else 'none'}"
                    ),
                    "escape_phase": "TURN",
                    "escape_attempt": self.escape_attempts,
                    "target_angle": nearest_angle,
                    "target_size": nearest_size,
                }

            if nearest_size is not None:
                self.escape_reference_size = nearest_size
            self.escape_phase = "CLEAR_PULSE"
            self.escape_phase_start_time = now
            phase = "CLEAR_PULSE"
            phase_elapsed = 0.0

        if phase == "CLEAR_PULSE":
            if phase_elapsed < self.escape_clear_pulse_sec:
                return {
                    "state": self.state,
                    "action": "ESCAPE",
                    "steer": 0.0,
                    "speed": self.escape_speed,
                    "count": count,
                    "reason": (
                        f"{self.escape_origin} escape CLEAR_PULSE "
                        f"attempt={self.escape_attempts}/{self.escape_max_attempts} "
                        f"{phase_elapsed:.2f}/{self.escape_clear_pulse_sec:.2f}s "
                        f"reference_bbox={self.escape_reference_size}"
                    ),
                    "escape_phase": "CLEAR_PULSE",
                    "escape_attempt": self.escape_attempts,
                    "target_angle": nearest_angle,
                    "target_size": nearest_size,
                    "reference_size": self.escape_reference_size,
                }

            self.escape_phase = "CHECK"
            self.escape_phase_start_time = now
            self.escape_missing_frames = 0
            return {
                "state": self.state,
                "action": "ESCAPE",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    f"{self.escape_origin} escape CHECK stop/settle "
                    f"0.00/{self.escape_check_settle_sec:.2f}s"
                ),
                "escape_phase": "CHECK",
                "escape_attempt": self.escape_attempts,
                "target_angle": nearest_angle,
                "target_size": nearest_size,
                "reference_size": self.escape_reference_size,
            }

        if phase != "CHECK":
            raise RuntimeError("unknown escape phase " + str(phase))

        if phase_elapsed < self.escape_check_settle_sec:
            return {
                "state": self.state,
                "action": "ESCAPE",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    f"{self.escape_origin} escape CHECK stop/settle "
                    f"{phase_elapsed:.2f}/{self.escape_check_settle_sec:.2f}s"
                ),
                "escape_phase": "CHECK",
                "escape_attempt": self.escape_attempts,
                "target_angle": nearest_angle,
                "target_size": nearest_size,
                "reference_size": self.escape_reference_size,
            }

        reference = self.escape_reference_size
        ratio = None
        if reference is not None and reference > 0 and nearest_size is not None:
            ratio = nearest_size / reference

        disappeared = nearest is None
        if disappeared:
            self.escape_missing_frames += 1
        else:
            self.escape_missing_frames = 0

        under_exit_threshold = (
            nearest_size is not None
            and self.escape_exit_bbox_size > 0
            and nearest_size <= self.escape_exit_bbox_size
        )
        improved = ratio is not None and ratio <= self.escape_bbox_improve_ratio
        three_marker_ready = count == 3
        missing_confirmed = (
            disappeared
            and self.escape_missing_frames >= self.escape_missing_confirm_frames
        )

        if disappeared and not missing_confirmed:
            return {
                "state": self.state,
                "action": "ESCAPE",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    f"{self.escape_origin} escape CHECK missing confirmation "
                    f"{self.escape_missing_frames}/{self.escape_missing_confirm_frames}"
                ),
                "escape_phase": "CHECK",
                "escape_attempt": self.escape_attempts,
                "reference_size": self.escape_reference_size,
                "bbox_ratio": ratio,
                "escape_missing_frames": self.escape_missing_frames,
            }

        if missing_confirmed or under_exit_threshold or improved or three_marker_ready:
            if missing_confirmed:
                why = (
                    "marker disappeared confirmed "
                    f"{self.escape_missing_frames}/{self.escape_missing_confirm_frames}"
                )
            elif under_exit_threshold:
                why = (
                    f"bbox {nearest_size:.0f} <= exit "
                    f"{self.escape_exit_bbox_size:.0f}"
                )
            elif improved:
                why = (
                    f"bbox improved ratio={ratio:.3f} <= "
                    f"{self.escape_bbox_improve_ratio:.3f}"
                )
            else:
                why = "3-marker geometry visible after clearance"
            return self._finish_escape(targets, now, why)

        if self.escape_attempts >= self.escape_max_attempts:
            ratio_text = "none" if ratio is None else f"{ratio:.3f}"
            return self._finish_escape(
                targets,
                now,
                (
                    "max escape attempts reached without bbox improvement "
                    f"ratio={ratio_text}"
                ),
            )

        self.escape_attempts += 1
        self.escape_phase = "TURN"
        self.escape_phase_start_time = now
        self.escape_missing_frames = 0
        if nearest_size is not None:
            self.escape_reference_size = nearest_size

        return {
            "state": self.state,
            "action": "ESCAPE",
            "steer": self.escape_steer_locked,
            "speed": self.escape_speed,
            "count": count,
            "reason": (
                f"{self.escape_origin} escape CHECK failed -> retry TURN "
                f"attempt={self.escape_attempts}/{self.escape_max_attempts} "
                f"bbox_ratio={ratio if ratio is not None else 'none'}"
            ),
            "escape_phase": "TURN",
            "escape_attempt": self.escape_attempts,
            "target_angle": nearest_angle,
            "target_size": nearest_size,
            "reference_size": self.escape_reference_size,
            "bbox_ratio": ratio,
        }

    def _initial_escape_update(self, targets, now):
        if self.escape_active:
            return self._escape_update(targets, now)

        nearest = self._nearest_target(targets)
        nearest_size = None if nearest is None else float(nearest["size"])

        should_escape = (
            nearest is not None
            and (
                self.initial_escape_trigger_bbox_size <= 0
                or nearest_size >= self.initial_escape_trigger_bbox_size
            )
        )

        if not should_escape:
            self.state = self.SEARCH
            self.good_geometry_frames = 0
            return self._search_update(
                targets,
                now,
                _escape_just_finished="opening-not-needed",
            )

        self._start_escape(nearest, targets, now, origin="opening")
        return self._escape_update(targets, now)

    def _reset_one_marker_confirmation(self):
        self.one_marker_near_times.clear()
        self.one_marker_near_frames = 0

    def _prune_one_marker_confirmation(self, now):
        if self.one_marker_escape_confirm_window_sec <= 0:
            self._reset_one_marker_confirmation()
            return
        cutoff = now - self.one_marker_escape_confirm_window_sec
        while self.one_marker_near_times and self.one_marker_near_times[0] < cutoff:
            self.one_marker_near_times.popleft()
        self.one_marker_near_frames = len(self.one_marker_near_times)

    def _record_one_marker_confirmation(self, now):
        self._prune_one_marker_confirmation(now)
        self.one_marker_near_times.append(now)
        self.one_marker_near_frames = len(self.one_marker_near_times)
        return self.one_marker_near_frames

    def _geometry_confirmation_grace(self, now, count, reason, **extra):
        if (
            self.good_geometry_frames <= 0
            or self.good_geometry_last_time is None
            or self.geometry_confirm_grace_sec <= 0
        ):
            return None

        elapsed = now - self.good_geometry_last_time
        if elapsed <= self.geometry_confirm_grace_sec:
            return {
                "state": self.state,
                "action": "HOLD",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    "3-marker confirmation dropout grace "
                    f"{elapsed:.2f}/{self.geometry_confirm_grace_sec:.2f}s "
                    f"after {self.good_geometry_frames}/"
                    f"{self.lock_confirm_frames}: {reason}"
                ),
                **extra,
            }

        self.good_geometry_frames = 0
        self.good_geometry_last_time = None
        return None

    def _search_update(self, targets, now, _escape_just_finished=None):
        if self.escape_active:
            return self._escape_update(targets, now)

        count = len(targets)

        if count == 0:
            self._prune_one_marker_confirmation(now)
            grace = self._geometry_confirmation_grace(now, count, "0 markers")
            if grace is not None:
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None
            return self._rotate(count, "0 markers -> search rotation")

        if count == 1:
            target = targets[0]
            target_size = float(target["size"])
            target_angle = float(target["angle"])

            grace = self._geometry_confirmation_grace(
                now,
                count,
                "temporarily only 1 marker",
                target_angle=target_angle,
                target_size=target_size,
            )
            if grace is not None:
                self._reset_one_marker_confirmation()
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None

            if _escape_just_finished is not None:
                self._reset_one_marker_confirmation()
                return self._rotate(
                    count,
                    "escape finished; 1 marker remains -> keep scan direction",
                    target_angle=target_angle,
                    target_size=target_size,
                )

            if (
                self.one_marker_escape_bbox_size > 0
                and target_size < self.one_marker_escape_bbox_size
            ):
                self._reset_one_marker_confirmation()
                return self._rotate(
                    count,
                    (
                        "1 marker below escape threshold "
                        f"{target_size:.0f} < "
                        f"{self.one_marker_escape_bbox_size:.0f} "
                        "-> keep scan direction"
                    ),
                    target_angle=target_angle,
                    target_size=target_size,
                )

            immediate = (
                self.one_marker_escape_immediate_bbox_size > 0
                and target_size >= self.one_marker_escape_immediate_bbox_size
            )
            hits = self._record_one_marker_confirmation(now)

            if not immediate and hits < self.one_marker_escape_confirm_frames:
                return {
                    "state": self.state,
                    "action": "HOLD",
                    "steer": 0.0,
                    "speed": 0,
                    "count": count,
                    "reason": (
                        "near 1-marker escape confirmation "
                        f"{hits}/{self.one_marker_escape_confirm_frames} "
                        f"within {self.one_marker_escape_confirm_window_sec:.2f}s "
                        f"bbox={target_size:.0f}"
                    ),
                    "target_angle": target_angle,
                    "target_size": target_size,
                }

            self._reset_one_marker_confirmation()
            origin = "dangerously-close-1-marker" if immediate else "near-1-marker"
            self._start_escape(target, targets, now, origin=origin)
            return self._escape_update(targets, now)

        if count == 2:
            self._prune_one_marker_confirmation(now)
            grace = self._geometry_confirmation_grace(
                now,
                count,
                "temporarily 2 markers",
            )
            if grace is not None:
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None

            # Only added behavior.
            # The original count==2 behavior is ROTATE.  When BOTH visible
            # balls are far enough that even the larger bbox is at/below the
            # configured threshold, approach that larger (nearer-looking)
            # ball.  State stays SEARCH, so once its bbox exceeds the
            # threshold the original count==2 ROTATE behavior resumes.
            largest = self._nearest_target(targets)
            if (
                largest is not None
                and self.far_approach_bbox_size > 0
                and float(largest["size"]) <= self.far_approach_bbox_size
            ):
                return {
                    "state": self.state,
                    "action": "APPROACH",
                    "steer": self._steer_to_angle(largest["angle"]),
                    "speed": self.approach_speed,
                    "count": count,
                    "reason": (
                        f"2 markers and largest bbox "
                        f"{float(largest['size']):.0f} <= "
                        f"{self.far_approach_bbox_size:.0f} "
                        "-> approach largest marker"
                    ),
                    "target_angle": float(largest["angle"]),
                    "target_size": float(largest["size"]),
                    "filtered_size": float(largest["size"]),
                }

            return self._rotate(
                count,
                "2 markers -> rotate until 3-marker geometry appears",
            )

        self._reset_one_marker_confirmation()

        if count != 3:
            grace = self._geometry_confirmation_grace(
                now,
                count,
                "temporarily 4+ markers",
            )
            if grace is not None:
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None
            return self._rotate(count, "4+ markers -> safe search rotation")

        ordered = sorted(targets, key=lambda target: target["angle"])
        left, middle, right = ordered

        left_gap = middle["angle"] - left["angle"]
        right_gap = right["angle"] - middle["angle"]
        side_reference = min(left["size"], right["size"])
        ratio = (
            middle["size"] / side_reference
            if side_reference > 0
            else float("inf")
        )

        geometry = {
            "left_angle": left["angle"],
            "middle_angle": middle["angle"],
            "right_angle": right["angle"],
            "left_size": left["size"],
            "middle_size": middle["size"],
            "right_size": right["size"],
            "middle_ratio": ratio,
            "left_gap": left_gap,
            "right_gap": right_gap,
        }

        gaps_ok = (
            left_gap >= self.middle_min_gap_deg
            and right_gap >= self.middle_min_gap_deg
        )
        middle_is_small = ratio <= self.middle_small_ratio

        if not gaps_ok:
            grace = self._geometry_confirmation_grace(
                now,
                count,
                "3 markers but angular gaps temporarily too small",
                **geometry,
            )
            if grace is not None:
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None
            return self._rotate(
                count,
                "3 markers but angular gaps too small -> rotate",
                **geometry,
            )

        if not middle_is_small:
            grace = self._geometry_confirmation_grace(
                now,
                count,
                "3 markers but middle ratio temporarily not small",
                **geometry,
            )
            if grace is not None:
                return grace

            self.good_geometry_frames = 0
            self.good_geometry_last_time = None
            return self._rotate(
                count,
                "3 markers but angular-middle bbox is not small -> rotate",
                **geometry,
            )

        self.good_geometry_frames += 1
        self.good_geometry_last_time = now

        if self.good_geometry_frames < self.lock_confirm_frames:
            return {
                "state": self.state,
                "action": "HOLD",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    "good 3-marker geometry confirmation "
                    f"{self.good_geometry_frames}/{self.lock_confirm_frames}"
                ),
                **geometry,
            }

        self.state = self.APPROACH
        self.locked_angle = middle["angle"]
        self.last_seen_time = now
        self.approach_start_time = now
        self.stop_frames = 0
        self.size_history.clear()
        self.size_history.append(middle["size"])

        return {
            "state": self.state,
            "action": "APPROACH",
            "steer": self._steer_to_angle(middle["angle"]),
            "speed": self.approach_speed,
            "count": count,
            "reason": "far middle marker locked -> enter goal",
            **geometry,
            "target_angle": middle["angle"],
            "target_size": middle["size"],
            "filtered_size": middle["size"],
        }

    def _find_locked_target(self, targets):
        if not targets or self.locked_angle is None:
            return None

        candidate = min(
            targets,
            key=lambda target: abs(target["angle"] - self.locked_angle),
        )
        if abs(candidate["angle"] - self.locked_angle) > self.track_max_jump_deg:
            return None
        return candidate

    def _abort_approach(self, count, reason):
        self.state = self.SEARCH
        self.good_geometry_frames = 0
        self.good_geometry_last_time = None
        self._reset_one_marker_confirmation()
        self._clear_tracking()
        return self._rotate(count, reason)

    def _approach_update(self, targets, now):
        count = len(targets)

        if (
            self.approach_start_time is not None
            and now - self.approach_start_time > self.approach_timeout_sec
        ):
            return self._abort_approach(
                count,
                f"approach timeout > {self.approach_timeout_sec:.1f}s -> reacquire",
            )

        target = self._find_locked_target(targets)

        if target is None:
            lost_sec = (
                now - self.last_seen_time
                if self.last_seen_time is not None
                else float("inf")
            )

            if lost_sec <= self.target_lost_grace_sec:
                return {
                    "state": self.state,
                    "action": "STRAIGHT_GRACE",
                    "steer": 0.0,
                    "speed": self.approach_speed,
                    "count": count,
                    "reason": f"locked marker temporarily lost for {lost_sec:.2f}s",
                }

            return self._abort_approach(
                count,
                "locked far marker lost -> return to 3-marker search",
            )

        self.locked_angle = target["angle"]
        self.last_seen_time = now
        self.size_history.append(target["size"])
        filtered_size = float(median(self.size_history))

        if self.stop_bbox_size > 0 and filtered_size >= self.stop_bbox_size:
            self.stop_frames += 1
        else:
            self.stop_frames = 0

        if self.stop_frames >= self.stop_confirm_frames:
            self.state = self.GOAL
            return {
                "state": self.state,
                "action": "STOP",
                "steer": 0.0,
                "speed": 0,
                "count": count,
                "reason": (
                    f"early STOP: locked bbox {filtered_size:.0f} "
                    f">= {self.stop_bbox_size:.0f}"
                ),
                "target_angle": target["angle"],
                "target_size": target["size"],
                "filtered_size": filtered_size,
                "stop_frames": self.stop_frames,
            }

        return {
            "state": self.state,
            "action": "APPROACH",
            "steer": self._steer_to_angle(target["angle"]),
            "speed": self.approach_speed,
            "count": count,
            "reason": "track locked far marker",
            "target_angle": target["angle"],
            "target_size": target["size"],
            "filtered_size": filtered_size,
            "stop_frames": self.stop_frames,
        }

    def update(self, targets, now=None):
        now = time.monotonic() if now is None else float(now)
        targets = self._normalize_targets(targets)

        if self.state == self.GOAL:
            return {
                "state": self.GOAL,
                "action": "STOP",
                "steer": 0.0,
                "speed": 0,
                "count": len(targets),
                "reason": "goal already reached",
            }

        if self.state == self.INITIAL_ESCAPE:
            return self._initial_escape_update(targets, now)

        if self.state == self.APPROACH:
            return self._approach_update(targets, now)

        return self._search_update(targets, now)
