import unittest
from qa05.lock_rule_engine import LockSample, evaluate_lock
from qa05.lock_rules_spec import RULES


class TestLockRuleEngine(unittest.TestCase):
    def test_valid_lock_inside_av_and_k4(self):
        samples = [
            LockSample(t * 0.5, "UAV-2", (0.40, 0.45, 0.50, 0.53))
            for t in range(0, 10)  # 4.5s
        ]
        res = evaluate_lock(samples)
        self.assertTrue(res.valid, res.reasons)
        self.assertGreaterEqual(res.locked_duration_s, RULES["min_lock_duration_s"]["value"])

    def test_k4_exact_boundary_accepted(self):
        # Genislik tam 0.05 (K4 siniri), AV icinde
        samples = [
            LockSample(0.0, "UAV-2", (0.45, 0.45, 0.50, 0.46)),
            LockSample(4.5, "UAV-2", (0.45, 0.45, 0.50, 0.46)),
        ]
        res = evaluate_lock(samples)
        self.assertNotIn("k4_size_below_min", res.reasons)

    def test_rejects_wrong_color_or_thick_stroke(self):
        samples = [
            LockSample(0.0, "UAV-2", (0.40, 0.45, 0.50, 0.53), bbox_color_hex="#00FF00", bbox_stroke_px=4),
            LockSample(4.5, "UAV-2", (0.40, 0.45, 0.50, 0.53), bbox_color_hex="#00FF00", bbox_stroke_px=4),
        ]
        res = evaluate_lock(samples)
        self.assertFalse(res.valid)
        self.assertIn("bbox_color_mismatch", res.reasons)
        self.assertIn("bbox_stroke_too_thick", res.reasons)

    def test_rejects_outside_av_margin(self):
        samples = [
            LockSample(0.0, "UAV-2", (0.20, 0.45, 0.30, 0.53)),
            LockSample(4.5, "UAV-2", (0.20, 0.45, 0.30, 0.53)),
        ]
        res = evaluate_lock(samples)
        self.assertFalse(res.valid)
        self.assertIn("outside_av_strike_zone", res.reasons)

    def test_rejects_low_fps_or_missing_timestamp(self):
        samples = [
            LockSample(0.0, "UAV-2", (0.40, 0.45, 0.50, 0.53), fps=10.0, has_top_right_server_timestamp=False),
            LockSample(4.5, "UAV-2", (0.40, 0.45, 0.50, 0.53), fps=10.0, has_top_right_server_timestamp=False),
        ]
        res = evaluate_lock(samples)
        self.assertFalse(res.valid)
        self.assertIn("fps_below_min", res.reasons)
        self.assertIn("missing_server_timestamp", res.reasons)

    def test_rejects_clock_skew_above_tolerance(self):
        skew = RULES["max_clock_skew_s"]["value"] + 0.25
        samples = [
            LockSample(0.0, "UAV-2", (0.40, 0.45, 0.50, 0.53), clock_skew_s=skew),
            LockSample(4.5, "UAV-2", (0.40, 0.45, 0.50, 0.53), clock_skew_s=skew),
        ]
        res = evaluate_lock(samples)
        self.assertFalse(res.valid)
        self.assertIn("clock_skew_exceeded", res.reasons)

    def test_rejects_geofence_breach_when_required(self):
        if not RULES["require_inside_geofence"]["value"]:
            self.skipTest("Geofence zorunlulugu kapali")
        samples = [
            LockSample(0.0, "UAV-2", (0.40, 0.45, 0.50, 0.53), inside_geofence=True),
            LockSample(2.5, "UAV-2", (0.40, 0.45, 0.50, 0.53), inside_geofence=False),
            LockSample(4.5, "UAV-2", (0.40, 0.45, 0.50, 0.53), inside_geofence=True),
        ]
        res = evaluate_lock(samples)
        self.assertFalse(res.valid)
        self.assertIn("geofence_breach", res.reasons)

    def test_cooldown_enforced_when_nonzero(self):
        cooldown = RULES["min_lock_cooldown_s"]["value"]
        samples = [
            LockSample(10.0, "UAV-2", (0.40, 0.45, 0.50, 0.53)),
            LockSample(14.5, "UAV-2", (0.40, 0.45, 0.50, 0.53)),
        ]
        res = evaluate_lock(samples, last_accepted_lock_end_s=10.0 + max(0.0, cooldown - 0.1))
        if cooldown > 0:
            self.assertIn("cooldown_not_met", res.reasons)
        else:
            self.assertNotIn("cooldown_not_met", res.reasons)


if __name__ == "__main__":
    unittest.main()
