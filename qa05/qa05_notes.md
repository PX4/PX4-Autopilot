# QA-05 Kilitlenme Kuralları ve Test Durumu

## Paket
- `constants.py`: 2026 Savaşan İHA şartnamesinden alınan kilitlenme ve puanlama sabitleri.
- `rules.py`: Kilitlenme kayıtlarının şartname kurallarına göre değerlendirilmesi.
- `tests/test_rules.py`: Kural, hata durumu ve sınır değer testleri.

## Uygulanan kurallar
- Kilitlenme süresi ve değerlendirme penceresi kontrolü.
- Zaman toleransı kontrolü.
- Hedef boyutu ve kutu içindeki hedef oranı kontrolü.
- Hedef merkezinin kutu içindeki konumu.
- Kutu çizgi kalınlığı ve görüntü hata oranı kontrolü.
- Paket gecikmesi kontrolü.
- Yerdeki hedef ve tekrarlanan hedef kontrolü.
- Otonom kilitlenme ve manuel mod doğrulaması.
- Hatalı kilitlenme cezası.

## Manuel mod doğrulaması
`manual_mode_during_lock` alanı, kilitlenme boyunca manuel uçuşun
gerçekleştiğine ilişkin doğrulanmış bilgiyi temsil eder. Bu alanın
gerçek uçuş modu veya pilot kontrol kayıtlarından beslenmesi gerekir.
Paket bu bilgiyi kendi başına uçuş telemetrisinden üretmez.

## Puanlama
`score_lock_evaluation()` tek bir kilitlenme sonucunun puanını döndürür:
- Otonom geçerli kilitlenme: +500
- Manuel geçerli kilitlenme: +50
- Hatalı kilitlenme: -30
- Geçersiz kilitlenme: 0

Bu fonksiyon yarışmanın toplam puanını hesaplamaz.

## Doğrulama
- Derleme: `python3 -m compileall -q qa05`
- Test: `PYTHONPATH=. python3 -m pytest -v qa05`
- Güncel test sonucu: 53 test başarılı.

## Reviewer ile netleştirilecek konular
1. Zaman toleransının değerlendirme penceresinde uygulanma biçimi.
2. Frame hata oranının toplam mı, ardışık mı hesaplandığı.
3. Manuel mod doğrulamasında kullanılacak gerçek uçuş kayıtları.
4. Paket şeması ve kesin zaman damgası.

## Kapsam ve sınırlamalar
Testlerin başarılı olması, gerçek uçuş veya video verilerinin
doğrulandığı anlamına gelmez. Bu paket kilitlenme kurallarını
değerlendiren yazılım katmanıdır. Gerçek SITL/uçuş verisi entegrasyonu
ayrı doğrulama gerektirir.

## Kapsam dışı
- Kamikaze / yerdeki QR hedefi okuma görevi QA-05 kapsamı dışındadır.
- QA-05 yalnızca havadaki rakip İHA kilitlenmesini değerlendirir.
- Kamikaze görevi, kendi veri modeli ve şartname kurallarıyla ayrı
  bir değerlendirme modülünde ele alınmalıdır.
