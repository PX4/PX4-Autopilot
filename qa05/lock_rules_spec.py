"""IP-QA-05 tek sabit dosyasi (2026 SUAS Handbook Sekil 2 & 4)."""

SPEC_VERSION = "suas-2026-ip-qa-05-v1"

RULES = {
    "ak_width_ratio": {"clause": "IP-QA-05 AK", "value": 1.0, "ambiguous": False},
    "ak_height_ratio": {"clause": "IP-QA-05 AK", "value": 1.0, "ambiguous": False},
    "av_x_range": {"clause": "IP-QA-05 AV", "value": (0.25, 0.75), "ambiguous": False},
    "av_y_range": {"clause": "IP-QA-05 AV", "value": (0.10, 0.90), "ambiguous": False},
    "k4_min_axis_ratio": {"clause": "IP-QA-05 K4", "value": 0.05, "ambiguous": False},
    "k4_recommended_axis_ratio": {"clause": "IP-QA-05 K4 (oneri)", "value": 0.06, "ambiguous": True},
    "min_width_px": {"clause": "IP-QA-05 Video", "value": 640, "ambiguous": False},
    "min_height_px": {"clause": "IP-QA-05 Video", "value": 480, "ambiguous": False},
    "min_fps": {"clause": "IP-QA-05 FPS", "value": 15.0, "ambiguous": False},
    "bbox_color_hex": {"clause": "IP-QA-05 Gorsel", "value": "#FF0000", "ambiguous": False},
    "max_bbox_stroke_px": {"clause": "IP-QA-05 Gorsel", "value": 3, "ambiguous": False},
    "max_clock_skew_s": {"clause": "IP-QA-05 NTP", "value": 0.5, "ambiguous": True},
    "min_lock_duration_s": {"clause": "Savasan/SUAS Sure", "value": 4.0, "ambiguous": True},
    "max_gap_tolerance_s": {"clause": "Savasan/SUAS Kesinti", "value": 0.2, "ambiguous": True},
    "min_lock_cooldown_s": {"clause": "Savasan/SUAS Cooldown", "value": 0.0, "ambiguous": True},
    "require_inside_geofence": {"clause": "Madde 9 / 7.2.2", "value": True, "ambiguous": True},
}
