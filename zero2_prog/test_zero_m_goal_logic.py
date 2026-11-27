"""PC-safe tests for ZERO_M_GOAL escape v4 + existing lock/approach logic."""

import unittest

from zero_m_goal_logic import ZeroMGoalLogic


def target(angle, size, score=0.9):
    side = size ** 0.5
    return {
        "angle": float(angle),
        "w": side,
        "h": side,
        "size": float(size),
        "score": float(score),
    }


class ZeroMGoalLogicTest(unittest.TestCase):
    def make_logic(self, **overrides):
        params = dict(
            min_moving_speed=60,
            search_steer=0.65,
            search_speed=60,
            escape_steer=1.0,
            escape_speed=60,
            initial_escape_min_sec=0.0,
            initial_escape_max_sec=0.0,
            initial_escape_exit_bbox_size=18000,
            initial_escape_trigger_bbox_size=18000,
            escape_turn_sec=0.35,
            escape_clear_min_sec=0.60,
            escape_clear_max_sec=1.20,
            escape_exit_bbox_size=18000,
            escape_turn_min_sec=0.20,
            escape_turn_disappear_min_sec=0.35,
            escape_turn_max_sec=0.70,
            escape_turn_exit_angle_deg=25.0,
            escape_clear_pulse_sec=0.20,
            escape_check_settle_sec=0.20,
            escape_missing_confirm_frames=3,
            escape_bbox_improve_ratio=0.90,
            escape_max_attempts=3,
            one_marker_escape_bbox_size=18000,
            one_marker_escape_confirm_frames=2,
            one_marker_escape_confirm_window_sec=0.40,
            one_marker_escape_immediate_bbox_size=80000,
            geometry_confirm_grace_sec=0.35,
            approach_speed=60,
            min_score=0.50,
            middle_small_ratio=0.80,
            middle_min_gap_deg=5.0,
            lock_confirm_frames=3,
            stop_bbox_size=18000,
            stop_confirm_frames=1,
            stop_filter_frames=1,
            target_lost_grace_sec=0.30,
            approach_timeout_sec=10.0,
        )
        params.update(overrides)
        return ZeroMGoalLogic(**params)

    def lock_far_marker(self, logic):
        detections = [
            target(-20, 12000),
            target(0, 6000),
            target(20, 12000),
        ]
        logic.update(detections, now=0.0)
        logic.update(detections, now=0.1)
        return logic.update(detections, now=0.2)

    def test_opening_good_three_markers_skips_escape(self):
        logic = self.make_logic()
        detections = [
            target(-20, 12000),
            target(0, 6000),
            target(20, 12000),
        ]
        d = logic.update(detections, now=0.0)
        self.assertEqual(logic.state, logic.SEARCH)
        self.assertEqual(d["action"], "HOLD")

    def test_opening_large_marker_starts_turn_away(self):
        logic = self.make_logic()
        detections = [
            target(-25, 6000),
            target(12, 26000),
            target(25, 6000),
        ]
        d = logic.update(detections, now=0.0)
        self.assertEqual(d["state"], logic.INITIAL_ESCAPE)
        self.assertEqual(d["action"], "ESCAPE")
        self.assertEqual(d["escape_phase"], "TURN")
        self.assertLess(d["steer"], 0.0)
        self.assertEqual(abs(d["steer"]), 1.0)

    def test_escape_does_not_flip_when_detection_disappears(self):
        logic = self.make_logic()
        near_right = [target(20, 30000)]

        d0 = logic.update(near_right, now=0.0)
        self.assertLess(d0["steer"], 0.0)

        # Marker disappears on next AI frame. v1 switched to +SEARCH rotation;
        # v2 must continue the same latched left escape.
        d1 = logic.update([], now=0.10)
        self.assertEqual(d1["action"], "ESCAPE")
        self.assertEqual(d1["escape_phase"], "TURN")
        self.assertLess(d1["steer"], 0.0)

    def test_escape_turn_then_short_clear_pulse_then_check(self):
        logic = self.make_logic()
        logic.update([target(20, 30000)], now=0.0)

        # Marker disappears after the minimum turn -> begin short forward pulse.
        d = logic.update([], now=0.40)
        self.assertEqual(d["action"], "ESCAPE")
        self.assertEqual(d["escape_phase"], "CLEAR_PULSE")
        self.assertEqual(d["steer"], 0.0)
        self.assertEqual(d["speed"], 60)

        # After 0.20s forward, first command is an explicit stationary CHECK.
        d = logic.update([], now=0.61)
        self.assertEqual(d["escape_phase"], "CHECK")
        self.assertEqual(d["speed"], 0)

    def test_escape_requires_three_stationary_missing_frames(self):
        logic = self.make_logic()
        logic.update([target(20, 30000)], now=0.0)
        logic.update([], now=0.40)
        logic.update([], now=0.61)

        # CHECK settles for 0.20s. A single missing inference is not success.
        d1 = logic.update([], now=0.82)
        self.assertEqual(d1["action"], "ESCAPE")
        self.assertEqual(d1["escape_phase"], "CHECK")
        self.assertEqual(d1["escape_missing_frames"], 1)

        d2 = logic.update([], now=0.89)
        self.assertEqual(d2["action"], "ESCAPE")
        self.assertEqual(d2["escape_missing_frames"], 2)

        d3 = logic.update([], now=0.96)
        self.assertEqual(logic.state, logic.SEARCH)
        self.assertEqual(d3["action"], "ROTATE")
        self.assertIn("marker disappeared confirmed", d3["escape_result"])
        self.assertLess(d3["steer"], 0.0)

    def test_turn_does_not_trust_early_disappearance(self):
        logic = self.make_logic()
        logic.update([target(20, 30000)], now=0.0)

        # This matches the real log failure: detection vanished around 0.15s.
        # v4 must keep turning instead of immediately entering CLEAR_PULSE.
        d = logic.update([], now=0.21)
        self.assertEqual(d["action"], "ESCAPE")
        self.assertEqual(d["escape_phase"], "TURN")

        d = logic.update([], now=0.36)
        self.assertEqual(d["escape_phase"], "CLEAR_PULSE")

    def test_bbox_improvement_finishes_escape(self):
        logic = self.make_logic()
        logic.update([target(20, 30000)], now=0.0)

        # At end of TURN, 30k becomes the reference bbox for the pulse.
        logic.update([target(30, 30000)], now=0.20)
        logic.update([target(30, 29000)], now=0.41)  # enter CHECK

        # 25k / 30k = 0.833 <= 0.90 -> moving direction is actually clearing.
        d = logic.update([target(30, 25000)], now=0.62)
        self.assertEqual(logic.state, logic.SEARCH)
        self.assertEqual(d["action"], "ROTATE")
        self.assertIn("bbox improved", d["escape_result"])

    def test_bbox_growth_retries_turn_in_same_direction(self):
        logic = self.make_logic()
        d0 = logic.update([target(20, 30000)], now=0.0)
        first_steer = d0["steer"]

        logic.update([target(30, 30000)], now=0.20)  # CLEAR_PULSE
        logic.update([target(30, 50000)], now=0.41)  # CHECK starts
        d = logic.update([target(30, 50000)], now=0.62)

        self.assertEqual(d["action"], "ESCAPE")
        self.assertEqual(d["escape_phase"], "TURN")
        self.assertEqual(d["escape_attempt"], 2)
        self.assertEqual(d["steer"], first_steer)
        self.assertGreater(d["bbox_ratio"], 1.0)

    def test_far_single_marker_does_not_escape(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        d = logic.update([target(20, 10000)], now=0.1)

        self.assertEqual(d["action"], "ROTATE")
        self.assertIn("below escape threshold", d["reason"])
        # v6 keeps the existing one-way scan direction.
        self.assertGreater(d["steer"], 0.0)

    def test_near_single_marker_requires_two_frames(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        d1 = logic.update([target(20, 22000)], now=0.1)
        self.assertEqual(d1["action"], "HOLD")
        self.assertIn("1/2", d1["reason"])

        d2 = logic.update([target(20, 23000)], now=0.2)
        self.assertEqual(d2["action"], "ESCAPE")
        self.assertEqual(d2["escape_phase"], "TURN")

    def test_near_single_confirmation_survives_brief_zero_marker_dropout(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        d1 = logic.update([target(20, 22000)], now=0.10)
        self.assertEqual(d1["action"], "HOLD")

        # AI flicker to 0 does not erase the recent hit.
        logic.update([], now=0.20)
        d2 = logic.update([target(20, 23000)], now=0.30)
        self.assertEqual(d2["action"], "ESCAPE")
        self.assertEqual(d2["escape_phase"], "TURN")

    def test_near_single_confirmation_survives_brief_two_marker_wobble(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        self.assertEqual(
            logic.update([target(20, 22000)], now=0.10)["action"],
            "HOLD",
        )
        logic.update([target(-10, 9000), target(20, 22000)], now=0.20)
        d = logic.update([target(20, 23000)], now=0.30)
        self.assertEqual(d["action"], "ESCAPE")

    def test_dangerously_close_single_marker_escapes_immediately(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        d = logic.update([target(5, 120000)], now=0.10)
        self.assertEqual(d["action"], "ESCAPE")
        self.assertEqual(d["escape_phase"], "TURN")
        self.assertIn("dangerously-close", d["reason"])

    def test_near_single_confirmation_resets_if_small(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.update([], now=0.0)

        self.assertEqual(
            logic.update([target(20, 22000)], now=0.1)["action"],
            "HOLD",
        )
        self.assertEqual(
            logic.update([target(20, 9000)], now=0.2)["action"],
            "ROTATE",
        )
        d = logic.update([target(20, 22000)], now=0.3)
        self.assertEqual(d["action"], "HOLD")
        self.assertIn("1/2", d["reason"])

    def test_geometry_confirmation_survives_brief_dropout(self):
        logic = self.make_logic()
        good = [
            target(-20, 12000),
            target(0, 6000),
            target(20, 12000),
        ]

        d1 = logic.update(good, now=0.0)
        self.assertIn("1/3", d1["reason"])

        d2 = logic.update([target(20, 22000)], now=0.1)
        self.assertEqual(d2["action"], "HOLD")
        self.assertIn("dropout grace", d2["reason"])

        d3 = logic.update(good, now=0.2)
        self.assertIn("2/3", d3["reason"])

        d4 = logic.update(good, now=0.3)
        self.assertEqual(d4["action"], "APPROACH")

    def test_geometry_grace_expires_then_escape_confirmation(self):
        logic = self.make_logic()
        good = [
            target(-20, 12000),
            target(0, 6000),
            target(20, 12000),
        ]

        logic.update(good, now=0.0)

        d1 = logic.update([target(20, 22000)], now=0.50)
        self.assertEqual(d1["action"], "HOLD")
        self.assertIn("1/2", d1["reason"])

        d2 = logic.update([target(20, 23000)], now=0.60)
        self.assertEqual(d2["action"], "ESCAPE")

    def test_far_single_marker_does_not_flip_scan_direction(self):
        logic = self.make_logic(initial_escape_trigger_bbox_size=999999)
        logic.search_direction = -1.0
        logic.update([], now=0.0)

        # Marker appears on the right, but scan must remain left.
        d = logic.update([target(25, 7000)], now=0.1)

        self.assertEqual(d["action"], "ROTATE")
        self.assertLess(d["steer"], 0.0)
        self.assertEqual(logic.search_direction, -1.0)

    def test_two_markers_far_approach_largest_then_rotate(self):
        logic = self.make_logic()

        # Only changed behavior: with exactly two markers, if even the
        # larger bbox is <= FAR_APPROACH_BBOX_SIZE, approach that larger one.
        d = logic.update(
            [target(-10, 10000), target(12, 9000)],
            now=0.0,
        )
        self.assertEqual(d["state"], logic.SEARCH)
        self.assertEqual(d["action"], "APPROACH")
        self.assertEqual(d["target_size"], 10000)
        self.assertEqual(d["speed"], 60)

        # Once the larger bbox exceeds the threshold, original behavior
        # resumes: two markers -> ROTATE.
        d = logic.update(
            [target(-10, 14500), target(12, 9000)],
            now=0.1,
        )
        self.assertEqual(d["state"], logic.SEARCH)
        self.assertEqual(d["action"], "ROTATE")
        self.assertEqual(d["speed"], 60)

    def test_low_score_fourth_detection_ignored(self):
        logic = self.make_logic()
        detections = [
            target(-29.4, 6000, 0.68),
            target(-3.1, 1664, 0.3203125),
            target(5.1, 8000, 0.68),
            target(17.7, 5600, 0.62),
        ]
        d = logic.update(detections, now=0.0)
        self.assertEqual(d["count"], 3)

    def test_middle_large_rotates(self):
        logic = self.make_logic()
        detections = [
            target(-29, 6000),
            target(5, 12000),
            target(18, 5600),
        ]
        d = logic.update(detections, now=0.0)
        self.assertEqual(d["action"], "ROTATE")

    def test_small_middle_locks_after_three_real_frames(self):
        logic = self.make_logic()
        detections = [
            target(-20, 12000),
            target(2, 6000),
            target(21, 11000),
        ]

        self.assertEqual(logic.update(detections, now=0.0)["action"], "HOLD")
        self.assertEqual(logic.update(detections, now=0.1)["action"], "HOLD")
        d = logic.update(detections, now=0.2)

        self.assertEqual(d["action"], "APPROACH")
        self.assertEqual(logic.state, logic.APPROACH)
        self.assertEqual(d["speed"], 60)
        self.assertAlmostEqual(d["target_angle"], 2.0)

    def test_approach_continues_with_locked_marker_only(self):
        logic = self.make_logic()
        self.lock_far_marker(logic)

        d = logic.update([target(1.5, 10000)], now=0.3)
        self.assertEqual(d["action"], "APPROACH")
        self.assertEqual(logic.state, logic.APPROACH)

    def test_short_locked_dropout_goes_straight(self):
        logic = self.make_logic()
        self.lock_far_marker(logic)

        d = logic.update([], now=0.4)
        self.assertEqual(d["action"], "STRAIGHT_GRACE")
        self.assertEqual(d["speed"], 60)

    def test_stop_on_first_18000_crossing(self):
        logic = self.make_logic()
        self.lock_far_marker(logic)

        d = logic.update([target(0, 17900)], now=0.3)
        self.assertEqual(d["action"], "APPROACH")

        d = logic.update([target(0, 18050)], now=0.4)
        self.assertEqual(d["action"], "STOP")
        self.assertEqual(logic.state, logic.GOAL)

    def test_all_nonzero_speeds_clamped_to_60(self):
        logic = self.make_logic(
            search_speed=10,
            escape_speed=20,
            approach_speed=30,
        )
        self.assertEqual(logic.search_speed, 60)
        self.assertEqual(logic.escape_speed, 60)
        self.assertEqual(logic.approach_speed, 60)


if __name__ == "__main__":
    unittest.main(verbosity=2)
