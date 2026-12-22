from dataclasses import dataclass
from math import isfinite
from numbers import Real
from typing import Literal

from qa05.constants import LOCK_CONSTANTS, LockSpecConstants


Verdict = Literal[
    "VALID_AUTONOMOUS",
    "VALID_MANUAL",
    "INVALID_LOCK",
    "PENALIZED_FALSE_LOCK",
]


@dataclass(frozen=True)
class LockRecord:
    # Kilitlenme zaman bilgileri
    lock_start_time_s: float
    lock_end_time_s: float
    reported_lock_end_time_s: float

    # Hedef boyutu
    horizontal_axis_ratio: float
    vertical_axis_ratio: float

    # Hedef ve kilitlenme dörtgeni geometrisi
    target_center_in_box: bool
    target_center_in_victory_area: bool
    box_center_in_victory_area: bool
    target_in_box_ratio: float

    # Bu oranlar hedefin kendi genişlik/yüksekliğine göre normalize edilir.
    center_offset_x_ratio: float
    center_offset_y_ratio: float

    box_stroke_px: int
    victory_area_stroke_px: int

    # Görüntü kalitesi
    frame_error_ratio: float
    error_at_edges: bool

    # Otonomluk
    autonomous_when_target_entered: bool
    autonomous_throughout: bool
    manual_region_selection: bool

    # Hedef ve paket bilgileri
    target_id: str
    target_on_ground: bool
    false_lock_detected: bool
    packet_delay_s: float

    # Pilot kumandasi veya yari-otonom mod ile manuel ucus dogrulamasi
    manual_mode_during_lock: bool = False


@dataclass(frozen=True)
class RuleEvaluation:
    verdict: Verdict
    rule_id: str
    reason: str


def invalid(reason: str, rule_id: str = "6.1.1") -> RuleEvaluation:
    return RuleEvaluation("INVALID_LOCK", rule_id, reason)


def evaluate_lock_record(
    rec: LockRecord,
    previous_target_id: str | None = None,
    c: LockSpecConstants = LOCK_CONSTANTS,
) -> RuleEvaluation:

    # 1. Açıkça hatalı kilitlenme bildirimi
    if rec.false_lock_detected:
        return RuleEvaluation(
            "PENALIZED_FALSE_LOCK",
            "7.2.2",
            "Hatali kilitlenme bildirimi",
        )

    # 2. Sayısal verilerin geçerliliği
    numeric_values = (
        rec.lock_start_time_s,
        rec.lock_end_time_s,
        rec.reported_lock_end_time_s,
        rec.horizontal_axis_ratio,
        rec.vertical_axis_ratio,
        rec.target_in_box_ratio,
        rec.center_offset_x_ratio,
        rec.center_offset_y_ratio,
        rec.frame_error_ratio,
        rec.packet_delay_s,
    )

    if any(
        isinstance(value, bool)
        or not isinstance(value, Real)
        or not isfinite(value)
        for value in numeric_values
    ):
        return invalid("Sayisal alanlarda gecersiz deger")

    if rec.target_on_ground:
        return invalid("Yerdeki hedefe kilitlenme")

    if not rec.target_id:
        return invalid("Hedef kimligi bos")

    # Aynı hedefe art arda kilitlenme yasaktır.
    # Şartname bu ihlal için doğrudan -30 ceza belirtmediğinden
    # cezalı yanlış kilitlenme değil, geçersiz kilitlenme sayılır.
    if previous_target_id is not None and rec.target_id == previous_target_id:
        return invalid("Ayni hedefe ardisik kilitlenme", "7.2.2")

    # 3. Zaman kontrolleri
    if rec.lock_end_time_s < rec.lock_start_time_s:
        return invalid("Kilitlenme bitis zamani baslangictan once")

    lock_duration = rec.lock_end_time_s - rec.lock_start_time_s

    if lock_duration < c.MIN_LOCK_DURATION_S_6_1_1:
        return invalid("Kesintisiz kilitlenme suresi 4 saniyeden az")

    # Bildirilen bitiş zamanından geriye doğru 5 saniyelik pencere.
    # 1 saniyelik tolerans ileri yönde de kullanılabilir.
    window_start = (
        rec.reported_lock_end_time_s - c.EVAL_WINDOW_S_6_1_1
    )
    window_end = (
        rec.reported_lock_end_time_s + c.LOCK_TOLERANCE_S_6_1_1
    )

    overlap_start = max(rec.lock_start_time_s, window_start)
    overlap_end = min(rec.lock_end_time_s, window_end)
    overlap_duration = max(0.0, overlap_end - overlap_start)

    if overlap_duration < c.MIN_LOCK_DURATION_S_6_1_1:
        return invalid(
            "Degerlendirme penceresinde kesintisiz 4 saniyelik kilitlenme yok"
        )

    # 4. Paket gönderim süresi
    if rec.packet_delay_s < 0:
        return invalid("Paket gecikme suresi negatif")

    if rec.packet_delay_s > c.MAX_PACKET_DELAY_S_6_1_1:
        return invalid("Kilitlenme paketi 2 saniyeden gec gonderilmis")

    # 5. Hedef boyutu
    if rec.horizontal_axis_ratio < 0 or rec.vertical_axis_ratio < 0:
        return invalid("Hedef boyut oranlari negatif")

    largest_axis_ratio = max(
        rec.horizontal_axis_ratio,
        rec.vertical_axis_ratio,
    )

    # Yatay veya dikey eksenlerden en az biri %5 olmalıdır.
    if largest_axis_ratio < c.MIN_TARGET_AXIS_RATIO_6_1_1:
        return invalid("Hedef boyutu %5 minimum esiginin altinda")

    # 6. Hedef ve kilitlenme dörtgeni geometrisi
    if not rec.target_center_in_victory_area:
        return invalid("Hedef merkezi hedef vurus alaninin disinda")

    if not rec.box_center_in_victory_area:
        return invalid("Kilitlenme dortgeni merkezi hedef vurus alaninin disinda")

    if not rec.target_center_in_box:
        return invalid("Hedef merkezi kilitlenme dortgeninin disinda")

    if not 0.0 <= rec.target_in_box_ratio <= 1.0:
        return invalid("Hedefin dortgen icindeki orani gecersiz")

    if rec.target_in_box_ratio < c.MIN_TARGET_IN_BOX_RATIO_6_1_1:
        return invalid("Kilitlenme dortgeni hedefin %90'ini kapsamiyor")

    # Oranlar hedef genişliği ve yüksekliğine göre normalize edilmiştir.
    if (
        abs(rec.center_offset_x_ratio) > 0.5
        or abs(rec.center_offset_y_ratio) > 0.5
    ):
        return invalid(
            "Dortgen merkezi ile hedef merkezi arasindaki mesafe fazla"
        )

    if any(
        isinstance(value, bool) or not isinstance(value, int)
        for value in (rec.box_stroke_px, rec.victory_area_stroke_px)
    ):
        return invalid("Dortgen cizgi kalinligi tam sayi olmali")

    if rec.box_stroke_px < 0 or rec.victory_area_stroke_px < 0:
        return invalid("Dortgen cizgi kalinligi negatif")

    if (
        rec.box_stroke_px > c.MAX_BOX_STROKE_PX_6_1_1
        or rec.victory_area_stroke_px > c.MAX_BOX_STROKE_PX_6_1_1
    ):
        return invalid("Dortgen cizgi kalinligi 3 pikselden fazla")

    # 7. Frame hata toleransı
    if not 0.0 <= rec.frame_error_ratio <= 1.0:
        return invalid("Frame hata orani gecersiz")

    if (
        rec.error_at_edges
        or rec.frame_error_ratio > c.MAX_FRAME_ERROR_RATIO_6_1_1
    ):
        return invalid(
            "Frame hata orani toleransi asildi veya baslangic/bitis frame'i hatali"
        )

    # 8. Otonom / manuel kilitlenme ayrımı
    is_autonomous = (
        rec.autonomous_when_target_entered
        and rec.autonomous_throughout
        and not rec.manual_region_selection
    )

    if is_autonomous:
        return RuleEvaluation(
            "VALID_AUTONOMOUS",
            "6.1.1",
            "Gecerli otonom kilitlenme",
        )

    if rec.manual_mode_during_lock:
        return RuleEvaluation(
            "VALID_MANUAL",
            "6.1.1",
            "Manuel modda gerceklesen gecerli kilitlenme",
        )

    return invalid(
        "Otonom kilitlenme sartlari saglanmadi ve manuel mod dogrulanmadi"
    )


def score_lock_evaluation(
    result: RuleEvaluation,
    c: LockSpecConstants = LOCK_CONSTANTS,
) -> float:
    """Tek bir kilitlenme sonucunun sartname puanini dondurur."""

    if result.verdict == "VALID_AUTONOMOUS":
        return c.SCORE_AUTONOMOUS_LOCK_7_2_2

    if result.verdict == "VALID_MANUAL":
        return c.SCORE_MANUAL_LOCK_7_2_2

    if result.verdict == "PENALIZED_FALSE_LOCK":
        return c.PENALTY_FALSE_LOCK_7_2_2

    return 0.0
