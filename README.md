# İP-QA-03 · Failsafe Tablosu ve SITL Senaryoları

- **Kart:** İP-QA-03
- **Sahip:** Fadwa
- **İnceleyen:** İrem
- **Durum:** Kısmi kanıt / Devam ediyor (3x tam geçiş henüz tamamlanmadı)

## 1. Amaç ve Kapsam
Bu doküman; RC kaybı, veri bağı (data link) kaybı, GPS kaybı ve geofence ihlali durumlarında uçağın şartname kurallarına göre davranışını PX4 SITL üzerinden doğrulamak, kural–parametre farklarını görünür kılmak ve ULog/Flight Review kanıtlarını tek yerde toplamak için hazırlanmıştır.

## 2. Dört Şartnamenin Kaynak İzlenebilirliği
| Kaynak / Şartname | Kapsam | Not |
| :--- | :--- | :--- |
| 2026 SUAS Team Handbook (Sabit Kanat / HTOL) | Dahil (yerel kontrol / operasyon) | RTL/RTH, manuel devir ve saha doğrulama kuralları |
| 2026 Savaşan İHA Yarışması (Sabit Kanat) | Dahil (SITL + teknik/saha) | RC, telemetri, geofence ve güç kesme maddeleri |
| 2026 Uluslararası İHA Yarışması (V6) | Dahil (SITL + teknik/operasyon) | 9.3.2, 9.2, 9.3.4, 8.1/9.4 ve 8.3.1/8.3.7 maddeleri |
| 2026 Su Altı Roket Yarışması (SARA) | Kapsam dışı (4. kaynak) | PX4/SITL otopilot kapsamı dışındadır; ayrı donanım/operasyon ekinde tutulur |

## 3. Failsafe Matrisi
| Şartname | Madde | Tetikleyici / Durum | Süre | Şartname Beklentisi | PX4 Referansı | Doğrulama Türü |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Savaşan İHA | 9 (Manuel) | RC kopması — Manuel mod | 10 sn | Uçuş sonlandırma (gaz kesik, tam yukarı irtifa, sağ dümen, sağ/sol kanatçık) | `COM_RC_LOSS_T`, `NAV_RCL_ACT` (uyumsuzluk notlu) | SITL + Teknik |
| Savaşan İHA | 9 (Otonom) | RC kopması — Otonom mod | Anında | RTL; belirlenen noktada çember atıp bekleme | `NAV_RCL_ACT` | SITL + Teknik |
| Savaşan İHA | 9 | Sunucuya telemetri gelmemesi | 10 sn / <10 sn'de 3+ | Alan işgal cezası ve hakem indirmesi | `COM_DL_LOSS_T`, `NAV_DLL_ACT` | Yazılım + Saha |
| Savaşan İHA | 7.2.2 | Telemetri eksik/sabit veri | >10 sn | İhraç cezası (-75 puan) | `COM_DL_LOSS_T` | Yazılım / Haberleşme |
| Savaşan İHA | 9 / 7.2.2 | Yatay/dikey sınır ihlali | 10 sn / 4. kez <10 sn | Elenme/indirme veya -200 puan | `GF_ACTION`, `GF_MAX_HOR_DIST`, `GF_MAX_VER_DIST` | Yazılım (Geofence) |
| Savaşan İHA | 6.3 | Aktif hava savunma / karıştırma | Her sn / >30 sn | -5 puan/sn; >30 sn'de indirme | `GF_ACTION` / Görev bölgesi | Yazılım / Operasyon |
| Savaşan İHA | 5 / 9.10 | Motor güç hattı kesme | Anlık | Bıçak/buton kesici (kablolu konnektör yasak) | Donanım | Donanım |
| Uluslararası V6 | 9.3.2 | RC sinyal kaybı | ≤5 sn | Otomatik failsafe moduna geçiş | `COM_RC_LOSS_T`, `NAV_RCL_ACT` | SITL + Teknik |
| Uluslararası V6 | 9.2 | Failsafe devreye girdiğinde | Anında | Gaz kesik, tam yukarı irtifa, sağ dümen, sağ eleron, flaplar tam aşağı | Donanım/PWM (`COM_FLT_MIC_EN` doğrudan aksiyon değil) | Donanım / PWM |
| Uluslararası V6 | 9.3.4 | Acil güç kesme anahtarı | ≤2 sn | Entegre anahtarla gücü tamamen kesme | Donanım | Donanım |
| Uluslararası V6 | 8.1 / 9.4 | Hakem tehlike görürse | Hakem komutu | Failsafe moduna geçiş ve güvenli iniş | Operasyonel / Kill | Operasyonel |
| Uluslararası V6 | Tanımlar / 8.3.1 | Uçuş bölgesi sınırı (120 m AGL) | 8.3.7 hakem iptali | Otomatik aksiyon tanımsız; hakem durdurabilir | `GF_MAX_VER_DIST`, `GF_ACTION` | Operasyonel / Hakem |
| 2026 SUAS | Failsafe / Op. | Yerel failsafe & manuel devir | Yerel / anında | Bulutsuz RTL/RTH, termination; manuel devirde tur başına dönüş | `NAV_RCL_ACT`, `NAV_DLL_ACT` | Saha / Operasyon |

## 4. PX4 Parametre Listesi ve Test Öncesi Değerleri
- `COM_RC_LOSS_T`: *(test öncesi okunan değer)*
- `NAV_RCL_ACT`: *(test öncesi okunan değer)*
- `COM_DL_LOSS_T`: *(test öncesi okunan değer)*
- `NAV_DLL_ACT`: *(test öncesi okunan değer)*
- `GF_ACTION`: *(test öncesi okunan değer)*
- `GF_MAX_HOR_DIST`: *(test öncesi okunan değer — `0` geofence'i devre dışı bırakır; testte sıfır dışı değer kullanılmalı)*
- `GF_MAX_VER_DIST`: *(test öncesi okunan değer)*
- Not: `COM_FLT_MIC_EN` bu matriste doğrudan failsafe aksiyonu olarak yazılmamıştır; davranış ilişkisi ayrıca doğrulanacaktır.

## 5. SITL Test Ortamı ve Sürüm Bilgisi
- Başlatma akışı: `HEADLESS=1` tek komutluk betik (`scripts/run_sitl.sh`) ile başlatma, görev yükleme ve kapatma.
- PX4 / simülasyon sürümü: *(koşum ortamındaki commit/tag ve araç zinciri bilgisi eklenecek)*
- Şema: `senaryo → tetikleme → beklenen/gözlenen`

## 6. RC Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | RC bağlantısı kesme | Mod/süreye göre RTL veya termination | — | — | — | — | — | Bekliyor |
| 2 | RC bağlantısı kesme | Mod/süreye göre RTL veya termination | — | — | — | — | — | Bekliyor |
| 3 | RC bağlantısı kesme | Mod/süreye göre RTL veya termination | — | — | — | — | — | Bekliyor |

## 7. Data Link Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | QGC/MAVLink heartbeat kesme | Data link failsafe / uyarı | Kısmi kanıt | — | Mevcut loglar | — | — | Devam ediyor |
| 2 | QGC/MAVLink heartbeat kesme | Data link failsafe / uyarı | — | — | — | — | — | Bekliyor |
| 3 | QGC/MAVLink heartbeat kesme | Data link failsafe / uyarı | — | — | — | — | — | Bekliyor |

## 8. GPS Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Failure injection (GPS) | Mod geçişi / kontrollü aksiyon | Manuel blind land kanıtı | — | `20_29_31.ulg` | — | — | Devam ediyor |
| 2 | Failure injection (GPS) | Mod geçişi / kontrollü aksiyon | — | — | — | — | — | Bekliyor |
| 3 | Failure injection (GPS) | Mod geçişi / kontrollü aksiyon | — | — | — | — | — | Bekliyor |

## 9. Geofence İhlali Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Yatay/dikey sınır aşımı | Geofence aksiyonu | Doğrulanmadı | — | Mevcut loglar | — | — | Bekliyor |
| 2 | Yatay/dikey sınır aşımı | Geofence aksiyonu | — | — | — | — | — | Bekliyor |
| 3 | Yatay/dikey sınır aşımı | Geofence aksiyonu | — | — | — | — | — | Bekliyor |

## 10. ULog ve Flight Review Kanıtları
- `20_29_31.ulg`: GPS kaybı — Koşu 1 (manuel blind land kanıtı); Flight Review zaman damgası log incelemesi sonrası eklenecek.
- Mevcut data link / geofence logları: *(dosya adları ve ilgili koşu eşleşmeleri eklenecek)*

## 11. Şartname–PX4 Uyumsuzlukları
- Manuel RC kopmasında şartnamenin istediği "uçuş sonlandırma / kontrol yüzeyi pozisyonu" ile PX4'ün `NAV_RCL_ACT` aksiyonu birebir aynı değildir; donanım/yazılım uyarlaması gerekir.
- Hakem komutu, fiziksel güç kesme, puan cezaları ve hakem tarafından indirme kuralları PX4 parametresiyle tek başına doğrulanamaz.
