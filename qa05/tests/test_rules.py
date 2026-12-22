import pytest

from qa05.rules import LockRecord, evaluate_lock_record, score_lock_evaluation


def make_record(**changes):
    values = {
        "lock_start_time_s": 0.0,
        "lock_end_time_s": 5.0,
        "reported_lock_end_time_s": 5.0,
        "horizontal_axis_ratio": 0.06,
        "vertical_axis_ratio": 0.06,
        "target_center_in_box": True,
        "target_center_in_victory_area": True,
        "box_center_in_victory_area": True,
        "target_in_box_ratio": 0.95,
        "center_offset_x_ratio": 0.0,
        "center_offset_y_ratio": 0.0,
        "box_stroke_px": 2,
        "victory_area_stroke_px": 2,
        "frame_error_ratio": 0.02,
        "error_at_edges": False,
        "autonomous_when_target_entered": True,
        "autonomous_throughout": True,
        "manual_region_selection": False,
        "target_id": "target-1",
        "target_on_ground": False,
        "false_lock_detected": False,
        "packet_delay_s": 1.0,
    }

    values.update(changes)
    return LockRecord(**values)


def test_valid_autonomous_lock():
    result = evaluate_lock_record(make_record())

    assert result.verdict == "VALID_AUTONOMOUS"


def test_low_target_ratio():
    rec = make_record(
        horizontal_axis_ratio=0.04,
        vertical_axis_ratio=0.04,
    )

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_frame_error():
    rec = make_record(error_at_edges=True)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_repeated_target():
    rec = make_record()

    result = evaluate_lock_record(
        rec,
        previous_target_id="target-1",
    )

    assert result.verdict == "INVALID_LOCK"


def test_ground_target():
    rec = make_record(target_on_ground=True)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_manual_lock():
    rec = make_record(
        autonomous_when_target_entered=False,
        manual_mode_during_lock=True,
    )

    result = evaluate_lock_record(rec)

    assert result.verdict == "VALID_MANUAL"


def test_non_autonomous_without_manual_confirmation():
    rec = make_record(autonomous_when_target_entered=False)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_manual_region_selection_is_not_autonomous():
    rec = make_record(
        manual_region_selection=True,
        manual_mode_during_lock=False,
    )

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_autonomous_score():
    result = evaluate_lock_record(make_record())
    assert score_lock_evaluation(result) == 500.0


def test_manual_score():
    rec = make_record(
        autonomous_when_target_entered=False,
        manual_mode_during_lock=True,
    )
    result = evaluate_lock_record(rec)
    assert score_lock_evaluation(result) == 50.0


def test_false_lock_penalty():
    result = evaluate_lock_record(make_record(false_lock_detected=True))
    assert score_lock_evaluation(result) == -30.0


def test_invalid_lock_score():
    result = evaluate_lock_record(
        make_record(target_on_ground=True)
    )
    assert score_lock_evaluation(result) == 0.0


def test_late_packet():
    rec = make_record(packet_delay_s=2.5)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_short_lock_duration():
    rec = make_record(lock_end_time_s=3.99)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_outside_evaluation_window():
    rec = make_record(reported_lock_end_time_s=10.0)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_target_center_outside_box():
    rec = make_record(target_center_in_box=False)

    result = evaluate_lock_record(rec)

    assert result.verdict == "INVALID_LOCK"


def test_false_lock():
    rec = make_record(false_lock_detected=True)

    result = evaluate_lock_record(rec)

    assert result.verdict == "PENALIZED_FALSE_LOCK"


def test_lock_with_distributed_time_tolerance():
    rec = make_record(
        lock_start_time_s=11.5,
        lock_end_time_s=15.5,
        reported_lock_end_time_s=15.0,
    )

    result = evaluate_lock_record(rec)

    assert result.verdict == "VALID_AUTONOMOUS"


def test_frame_error_exact_limit():
    result = evaluate_lock_record(make_record(frame_error_ratio=0.05))
    assert result.verdict == "VALID_AUTONOMOUS"


def test_frame_error_above_limit():
    result = evaluate_lock_record(make_record(frame_error_ratio=0.050001))
    assert result.verdict == "INVALID_LOCK"


def test_box_stroke_exact_limit():
    result = evaluate_lock_record(make_record(box_stroke_px=3))
    assert result.verdict == "VALID_AUTONOMOUS"


def test_box_stroke_above_limit():
    result = evaluate_lock_record(make_record(box_stroke_px=4))
    assert result.verdict == "INVALID_LOCK"


def test_target_box_exact_limit():
    result = evaluate_lock_record(make_record(target_in_box_ratio=0.90))
    assert result.verdict == "VALID_AUTONOMOUS"


def test_target_box_below_limit():
    result = evaluate_lock_record(make_record(target_in_box_ratio=0.899999))
    assert result.verdict == "INVALID_LOCK"


def test_packet_delay_exact_limit():
    result = evaluate_lock_record(make_record(packet_delay_s=2.0))
    assert result.verdict == "VALID_AUTONOMOUS"


def test_packet_delay_above_limit():
    result = evaluate_lock_record(make_record(packet_delay_s=2.000001))
    assert result.verdict == "INVALID_LOCK"


@pytest.mark.parametrize(
    "field,value",
    [
        ("lock_start_time_s", float("nan")),
        ("lock_end_time_s", float("inf")),
        ("reported_lock_end_time_s", float("-inf")),
        ("horizontal_axis_ratio", float("nan")),
        ("vertical_axis_ratio", float("inf")),
        ("target_in_box_ratio", float("nan")),
        ("center_offset_x_ratio", float("inf")),
        ("center_offset_y_ratio", float("nan")),
        ("frame_error_ratio", float("inf")),
        ("packet_delay_s", float("nan")),
        ("packet_delay_s", "1.0"),
        ("packet_delay_s", True),
    ],
)
def test_invalid_numeric_values(field, value):
    result = evaluate_lock_record(make_record(**{field: value}))
    assert result.verdict == "INVALID_LOCK"


@pytest.mark.parametrize(
    "field",
    ["box_stroke_px", "victory_area_stroke_px"],
)
@pytest.mark.parametrize("value", [True, 2.5, "2"])
def test_stroke_must_be_integer(field, value):
    result = evaluate_lock_record(make_record(**{field: value}))
    assert result.verdict == "INVALID_LOCK"


@pytest.mark.parametrize(
    "changes",
    [
        {"target_center_in_victory_area": False},
        {"box_center_in_victory_area": False},
        {"center_offset_x_ratio": 0.5001},
        {"center_offset_x_ratio": -0.5001},
        {"center_offset_y_ratio": 0.5001},
        {"center_offset_y_ratio": -0.5001},
    ],
)
def test_invalid_geometry(changes):
    result = evaluate_lock_record(make_record(**changes))
    assert result.verdict == "INVALID_LOCK"


def test_valid_result_rule_id():
    result = evaluate_lock_record(make_record())
    assert result.rule_id == "6.1.1"


def test_false_lock_rule_id():
    result = evaluate_lock_record(make_record(false_lock_detected=True))
    assert result.rule_id == "7.2.2"


def test_repeated_target_rule_id():
    result = evaluate_lock_record(
        make_record(),
        previous_target_id="target-1",
    )
    assert result.rule_id == "7.2.2"
