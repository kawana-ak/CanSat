"""PC-side smoke tests for ZERO_M_GOAL v9 logic."""

from zero_m_goal_logic import ZeroMGoalLogic


def ball(size, angle, score=0.9):
    return {"size": size, "angle": angle, "score": score}


def run():
    # 2-ball recovery: smallest 8k -> approach, then 14k+ -> SEARCH/HOLD.
    logic = ZeroMGoalLogic(
        initial_escape_trigger_bbox_size=999999,
        two_marker_recovery_bbox_size=14000,
        search_timeout_sec=180,
    )
    d = logic.update([ball(8000, -10), ball(15000, 15)], now=0.0)
    assert d["state"] == logic.RECOVERY_APPROACH
    assert d["action"] == "APPROACH"
    assert d["target_size"] == 8000

    d = logic.update([ball(14500, -5), ball(17000, 17)], now=0.2)
    assert d["state"] == logic.SEARCH
    assert d["action"] == "HOLD"

    # If smaller bbox is already above recovery bbox, just SEARCH.
    logic = ZeroMGoalLogic(
        initial_escape_trigger_bbox_size=999999,
        two_marker_recovery_bbox_size=14000,
        search_timeout_sec=180,
    )
    d = logic.update([ball(15000, -10), ball(17000, 10)], now=0.0)
    assert d["state"] == logic.SEARCH
    assert d["action"] == "ROTATE"

    # 3-minute fallback: smallest current bbox is selected.
    logic = ZeroMGoalLogic(
        initial_escape_trigger_bbox_size=999999,
        search_timeout_sec=180,
        timeout_rush_stop_bbox_size=22000,
    )
    logic.update([], now=0.0)
    d = logic.update([ball(7000, -20), ball(9000, 20)], now=181.0)
    assert d["state"] == logic.TIMEOUT_RUSH
    assert d["action"] == "APPROACH"
    assert d["target_size"] == 7000

    # Rush ends at aggressive bbox and returns normal STOP.
    d = logic.update([ball(23000, -2), ball(25000, 20)], now=182.0)
    assert d["state"] == logic.GOAL
    assert d["action"] == "STOP"

    # No target at 3 minutes -> stay in fallback and rotate until visible.
    logic = ZeroMGoalLogic(
        initial_escape_trigger_bbox_size=999999,
        search_timeout_sec=180,
    )
    logic.update([], now=0.0)
    d = logic.update([], now=181.0)
    assert d["state"] == logic.TIMEOUT_RUSH
    assert d["action"] == "ROTATE"

    print("ZERO_M_GOAL v9 smoke tests: PASS")


if __name__ == "__main__":
    run()
