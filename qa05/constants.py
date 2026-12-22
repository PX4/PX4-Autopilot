# Savaşan IHA 2026 sartnamesi kilitlenme sabitleri (tek kaynak)
from dataclasses import dataclass


@dataclass(frozen=True)
class LockSpecConstants:
    MIN_LOCK_DURATION_S_6_1_1: float = 4.0  # Minimum kesintisiz kilitlenme suresi (sn)
    EVAL_WINDOW_S_6_1_1: float = 5.0  # Degerlendirme penceresi (sn)
    LOCK_TOLERANCE_S_6_1_1: float = 1.0  # Tolerans payi (sn)
    MIN_TARGET_AXIS_RATIO_6_1_1: float = 0.05  # Yatay/dikey minimum hedef orani (%5)
    RECOMMENDED_TARGET_AXIS_RATIO_6_1_1: float = 0.06  # Onerilen hedef orani (%6)
    MIN_TARGET_IN_BOX_RATIO_6_1_1: float = 0.90  # Hedefin kutu icinde olma orani (%90)
    MAX_BOX_STROKE_PX_6_1_1: int = 3  # Maksimum cizgi kalinligi (piksel)
    MAX_FRAME_ERROR_RATIO_6_1_1: float = 0.05  # Eksik/hatali frame toleransi (%5)
    MAX_PACKET_DELAY_S_6_1_1: float = 2.0  # Paket gonderim gecikme siniri (sn)
    MIN_VIDEO_FPS_6_1_1: int = 15  # Minimum video FPS
    MIN_SERVER_HZ_6_1_3: float = 1.0  # Sunucu veri hizi alt siniri (Hz)
    MAX_SERVER_HZ_6_1_3: float = 2.0  # Sunucu veri hizi ust siniri (Hz)
    MAX_TELEMETRY_GAP_S_7_2_2: float = 10.0  # Telemetri kopma siniri (sn)
    PENALTY_FALSE_LOCK_7_2_2: float = -30.0  # Hatali kilitlenme ceza puani
    SCORE_AUTONOMOUS_LOCK_7_2_2: float = 500.0  # Otonom kilitlenme puani
    SCORE_MANUAL_LOCK_7_2_2: float = 50.0  # Manuel kilitlenme puani


LOCK_CONSTANTS = LockSpecConstants()
