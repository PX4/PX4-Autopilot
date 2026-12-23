from dataclasses import dataclass
from typing import Iterable, List, Tuple
from .lock_rules_spec import RULES


@dataclass(frozen=True)
class LockSample:
    t_s: float
    target_id: str
    bbox_norm: Tuple[float, float, float, float]  # (x_min, y_min, x_max, y_max) normalized [0, 1]
    frame_size_px: Tuple[int, int] = (640, 480)
    fps: float = 15.0
    has_top_right_server_timestamp: bool = True
    clock_skew_s: float = 0.0
    bbox_color_hex: str = "#FF0000"
    bbox_stroke_px: int = 2
    inside_geofence: bool = True
    valid_detection: bool = True


@dataclass
class LockEvaluation:
    valid: bool
    locked_duration_s: float
    reasons: List[str]
    ambiguous_clauses: List[str]


def _sample_ok(s: LockSample) -> Tuple[bool, List[str]]:
    reasons: List[str] = []
    x0, y0, x1, y1 = s.bbox_norm
    w_ratio = max(0.0, x1 - x0)
    h_ratio = max(0.0, y1 - y0)

    av_x0, av_x1 = RULES["av_x_range"]["value"]
    av_y0, av_y1 = RULES["av_y_range"]["value"]
    min_w, min_h = RULES["min_width_px"]["value"], RULES["min_height_px"]["value"]

    if not s.valid_detection:
        reasons.append("invalid_detection")
    if s.frame_size_px[0] < min_w or s.frame_size_px[1] < min_h:
        reasons.append("resolution_below_min")
    if s.fps < RULES["min_fps"]["value"]:
        reasons.append("fps_below_min")
    if not s.has_top_right_server_timestamp:
        reasons.append("missing_server_timestamp")
    if abs(s.clock_skew_s) > RULES["max_clock_skew_s"]["value"]:
        reasons.append("clock_skew_exceeded")
    if s.bbox_color_hex.upper() != RULES["bbox_color_hex"]["value"]:
        reasons.append("bbox_color_mismatch")
    if s.bbox_stroke_px > RULES["max_bbox_stroke_px"]["value"]:
        reasons.append("bbox_stroke_too_thick")
    if max(w_ratio, h_ratio) + 1e-9 < RULES["k4_min_axis_ratio"]["value"]:
        reasons.append("k4_size_below_min")
    if not (x0 >= av_x0 and x1 <= av_x1 and y0 >= av_y0 and y1 <= av_y1):
        reasons.append("outside_av_strike_zone")
    if RULES["require_inside_geofence"]["value"] and not s.inside_geofence:
        reasons.append("geofence_breach")

    return (len(reasons) == 0), reasons


def evaluate_lock(
    samples: Iterable[LockSample],
    last_accepted_lock_end_s: float | None = None,
) -> LockEvaluation:
    ordered = sorted(samples, key=lambda s: s.t_s)
    ambiguous = sorted({m["clause"] for m in RULES.values() if m["ambiguous"]})
    if not ordered:
        return LockEvaluation(False, 0.0, ["no_samples"], ambiguous)

    cooldown = RULES["min_lock_cooldown_s"]["value"]
    reasons: List[str] = []
    if last_accepted_lock_end_s is not None and (ordered[0].t_s - last_accepted_lock_end_s) < cooldown:
        reasons.append("cooldown_not_met")

    max_gap = RULES["max_gap_tolerance_s"]["value"]
    min_dur = RULES["min_lock_duration_s"]["value"]

    active_duration = 0.0
    gap_accum = 0.0
    prev_t = ordered[0].t_s

    for i, s in enumerate(ordered):
        ok, sample_reasons = _sample_ok(s)
        if i == 0:
            if not ok:
                reasons.extend(sample_reasons)
            continue

        dt = max(0.0, s.t_s - prev_t)
        prev_t = s.t_s
        if ok:
            active_duration += dt
            gap_accum = 0.0
        else:
            gap_accum += dt
            reasons.extend(sample_reasons)
            if gap_accum > max_gap:
                reasons.append("lock_interrupted_exceeded_gap")
                active_duration = 0.0
                gap_accum = 0.0

    if active_duration < min_dur:
        reasons.append(f"duration_below_min:{active_duration:.2f}<{min_dur:.2f}")

    dedup_reasons = list(dict.fromkeys(reasons))
    return LockEvaluation(
        valid=(len(dedup_reasons) == 0),
        locked_duration_s=round(active_duration, 3),
        reasons=dedup_reasons,
        ambiguous_clauses=ambiguous,
    )
