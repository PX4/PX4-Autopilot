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
Kaynak: ULog `initial_parameters` snapshot (2026-12-23)
- `COM_RC_LOSS_T`: `0.5` (tüm 4 logda aynı)
- `NAV_RCL_ACT`: `2` (tüm 4 logda aynı)
- `COM_DL_LOSS_T`: `10` (tüm 4 logda aynı)
- `NAV_DLL_ACT`: `2` (`logs/qa03_latest_20261223_180054.ulg`, `logs/qa03_17_31_40.ulg`) / `0` (`fs/log/2026-12-23/15_00_57.ulg`, `15_01_35.ulg`)
- `GF_ACTION`: `2` (tüm 4 logda aynı)
- `GF_MAX_HOR_DIST`: `15.0` (`logs/qa03_latest_20261223_180054.ulg`) / `0.0` (diğer 3 logda devre dışı)
- `GF_MAX_VER_DIST`: `0.0` (tüm 4 logda devre dışı)
- Not: `COM_FLT_MIC_EN` bu matriste doğrudan failsafe aksiyonu olarak yazılmamıştır; davranış ilişkisi ayrıca doğrulanacaktır.

## 5. SITL Test Ortamı ve Sürüm Bilgisi
- Başlatma akışı: `HEADLESS=1` tek komutluk betik (`scripts/run_sitl.sh`) ile başlatma, görev yükleme ve kapatma.
- PX4 / simülasyon sürümü: *(koşum ortamındaki commit/tag ve araç zinciri bilgisi eklenecek)*
- Şema: `senaryo → tetikleme → beklenen/gözlenen`

## 6. RC Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | RC bağlantısı kesme | Mod/süreye göre RTL veya termination | SITL başlatıldı (`heartbeat_sys=0`); failsafe tetiklenmedi | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=2` | `logs/qa03_latest_20261223_204615.ulg` *(ortak hash)* | — | Tetikleme kancası eksik; `run_qa03.sh` kopyası ortak hash | Bekliyor |
| 2 | RC bağlantısı kesme | Mod/süreye göre RTL veya termination | SITL başlatıldı (`heartbeat_sys=1`); failsafe tetiklenmedi | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=2` | `logs/qa03_latest_20261223_204639.ulg` *(ortak hash)* | — | Tetikleme kancası eksik; `run_qa03.sh` kopyası ortak hash | Bekliyor |
| 3 | RC bağlantısı kesme | RTL veya termination (`<=5-10 sn`) | `UNKNOWN->AUTO:LOITER` (`run_id=20261223_211051`); yeni `.ulg` üretilmedi | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=0.0` | *Yeni ULog yok* | — | Parametre/PX4 farkı (`NAV_RCL_ACT=0.0`, `LOITER` vs RTL/termination) + ULog eksik | Kısmi / Doğrulandı (ULog bekliyor) |

## 7. Data Link Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | QGC/MAVLink heartbeat kesme | Data link failsafe / uyarı | Kısmi kanıt (`NAV_DLL_ACT=0` kaydı) | `COM_DL_LOSS_T=10, NAV_DLL_ACT=0` | `fs/log/2026-12-23/15_00_57.ulg` | — | Parametre (`NAV_DLL_ACT=0` iken aksiyon devre dışı) | Devam ediyor |
| 2 | QGC/MAVLink heartbeat kesme | Data link failsafe / uyarı | SITL başlatıldı (`heartbeat_sys=1`); failsafe tetiklenmedi | `COM_DL_LOSS_T=10, NAV_DLL_ACT=2` | `logs/qa03_latest_20261223_204731.ulg` *(ortak hash)* | — | Tetikleme kancası eksik; `run_qa03.sh` kopyası ortak hash | Bekliyor |
| 3 | QGC/MAVLink heartbeat kesme | Uyarı / RTL veya ceza kaydı | `UNKNOWN->AUTO:LOITER` (`run_id=20261223_211123`); yeni `.ulg` üretilmedi | `COM_DL_LOSS_T=0.0, NAV_DLL_ACT=0.0` | *Yeni ULog yok* | — | Parametre/PX4 farkı (`NAV_DLL_ACT=0.0`) + ULog eksik | Kısmi / Doğrulandı (ULog bekliyor) |

## 8. GPS Kaybı Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Failure injection (GPS) | Mod geçişi / kontrollü aksiyon | Manuel blind land notu (CSV referansı `2026-12-22/20_29_31.ulg`, diskte doğrulanmadı) | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=2` | `rootfs/fs/log/2026-12-22/20_29_31.ulg` *(mevcut)* | — | Kayıt diskte teyit edilmedi | Devam ediyor |
| 2 | Failure injection (GPS) | Mod geçişi / kontrollü aksiyon | SITL başlatıldı (`heartbeat_sys=1`); failsafe tetiklenmedi | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=2` | `logs/qa03_latest_20261223_204820.ulg` *(ortak hash)* | — | Tetikleme kancası eksik; `run_qa03.sh` kopyası ortak hash | Bekliyor |
| 3 | Failure injection (GPS) | Blind land / güvenli iniş | `UNKNOWN->AUTO:LOITER` geçişi (`run_id=20261223_210922`); yeni `.ulg` üretilmedi | `COM_RC_LOSS_T=0.5, NAV_RCL_ACT=0.0, GF_ACTION=0.0` | *Yeni ULog yok* (`rootfs/fs/log/2026-12-22/20_29_31.ulg` mevcut) | — | Parametre/PX4 farkı (`NAV_RCL_ACT=0.0`, `LOITER` vs blind land) + ULog eksik | Kısmi / Doğrulandı (ULog bekliyor) |
- `fs/log` SHA-256 doğrulaması: `18_09_26.ulg` (`7b2aec46...`), `18_10_54.ulg` (`73d84b1a...`), `18_11_26.ulg` (`741d6dd0...`) ve `18_18_02.ulg` (`ff29bf8f...`) ayrı koşu kayıtlarıdır; Flight Review zaman damgaları harici yükleme yapılmadığı için boş bırakılmıştır.
- `fs/log` SHA-256 doğrulaması: `18_09_26.ulg` (`7b2aec46...`), `18_10_54.ulg` (`73d84b1a...`), `18_11_26.ulg` (`741d6dd0...`) ve `18_18_02.ulg` (`ff29bf8f...`) ayrı koşu kayıtlarıdır; Flight Review zaman damgaları harici yükleme yapılmadığı için boş bırakılmıştır.

## 9. Geofence İhlali Test Sonuçları (3 Koşum)
| Koşu | Tetikleme | Beklenen | Gözlenen | PX4 Parametreleri | ULog ID | Flight Review Zamanı | Fark Sebebi | Durum |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | Yatay/dikey sınır aşımı | Geofence aksiyonu | Doğrulanmadı (`GF_MAX_HOR_DIST=15.0` aktif log mevcut) | `GF_ACTION=2, GF_MAX_HOR_DIST=15.0, GF_MAX_VER_DIST=0.0` | `logs/qa03_latest_20261223_180054.ulg` | — | Parametre (`GF_MAX_VER_DIST=0.0` dikey sınır kapalı) | Bekliyor |
| 2 | Yatay/dikey sınır aşımı | Geofence aksiyonu | SITL başlatıldı (`heartbeat_sys=1`); failsafe tetiklenmedi | `GF_ACTION=2, GF_MAX_HOR_DIST=15.0, GF_MAX_VER_DIST=0.0` | `logs/qa03_latest_20261223_204909.ulg` *(ortak hash)* | — | Tetikleme kancası eksik; `run_qa03.sh` kopyası ortak hash | Bekliyor |
| 3 | Sınır dışı hedef / ihlal | RTL / termination / ceza kaydı | `UNKNOWN->AUTO:LOITER` (`run_id=20261223_211801`; önceki `211154`/`211628` `TypeError` giderildi); yeni `.ulg` üretilmedi | `GF_ACTION=0.0, GF_MAX_HOR_DIST=0.0` | *Yeni ULog yok* | — | Parametre/PX4 farkı (`GF_ACTION=0.0`, `LOITER` vs RTL/termination) + ULog eksik | Kısmi / Doğrulandı (ULog bekliyor) |

## 10. ULog ve Flight Review Kanıtları
- `logs/qa03_latest_20261223_204615.ulg` .. `204935.ulg` (9 dosya): Tümü aynı SHA-256 (`22cee4f19390...`) değerine sahip kopyalardır; koşu bazlı bağımsız failsafe kanıtı sayılmaz.
- `run_id=20261223_210922` (`gps_loss`), `20261223_211051` (`rc_loss`), `20261223_211123` (`data_link_loss`), `20261223_211801` (`geofence_breach`): `UNKNOWN->AUTO:LOITER` doğrulandı, ancak `run_qa03.sh` yeni `.ulg` üretmedi; okunan parametrelerde `NAV_RCL_ACT=0.0`, `NAV_DLL_ACT=0.0`, `GF_MAX_HOR_DIST=0.0` görüldü.
- `run_id=20261223_211154` ve `20261223_211628` (`geofence_breach`): `qa03_runner.py` 16-argüman düzeltmesi öncesi `TypeError` ile sonlandı.
- `logs/qa03_latest_20261223_180054.ulg`: `GF_MAX_HOR_DIST=15.0`, `NAV_DLL_ACT=2` (önceki geofence kaydı).
- `fs/log/2026-12-23/15_00_57.ulg`: `NAV_DLL_ACT=0`, `GF_MAX_HOR_DIST=0.0` (data link Koşu 1 kaydı).
- `build/px4_sitl_default/rootfs/fs/log/2026-12-22/20_29_31.ulg`: Diskte teyit edildi (GPS kanıtı referansı; koşu bazlı `210922/211051/211123/211801` için yeni `.ulg` üretilmedi).

## 11. Şartname–PX4 Uyumsuzlukları
- Manuel RC kopmasında şartnamenin istediği "uçuş sonlandırma / kontrol yüzeyi pozisyonu" ile PX4'ün `NAV_RCL_ACT` aksiyonu birebir aynı değildir; donanım/yazılım uyarlaması gerekir.
- Hakem komutu, fiziksel güç kesme, puan cezaları ve hakem tarafından indirme kuralları PX4 parametresiyle tek başına doğrulanamaz.

## Parametre Değişikliği İnceleme Kaydı
- 1. İnceleme (İrem / teknik kontrol): Bekliyor — `NAV_RCL_ACT`, `NAV_DLL_ACT`, `GF_ACTION` snapshot ve `0.0` okuma farkı.
- 2. İnceleme (kapanış doğrulaması): Bekliyor — `run_qa03.sh` 3x tekrar (`QA03_REPEAT=3`) ve `fs/log` ULog eşleşmesi sonrası.

## 20261223_213730 (gps_loss 3x) Doğrulama Özeti
- Koşu kimliği: `20261223_213730` (`QA03_REPEAT=3`, `exit=0`), ULog: `fs/log/2026-12-23/18_37_33.ulg`.
- `r1` / `r2`: `mav_ok=True (heartbeat_sys=1)` — `qa03_results_20261223_213730_r1.csv`, `r2.csv` ve ilgili `.md` dosyaları üretildi.
- `r3`: `mav_ok=True (heartbeat_sys=0)` — 3. turda sistem heartbeat'i `0` okundu; tam 3x tutarlılık için `r3` ayrı notlandı.

## 20261223_214406 & 214554 (3x Aktif Enjeksiyon) Özeti
- `gps_loss` (`20261223_214406`, `18_44_10.ulg`): `r1` `VERIFIED`, `r2`/`r3` `UNTRIGGERED` (`AUTO:LOITER`).
- `rc_loss` (`20261223_214554`, `18_45_57.ulg`): `r1`/`r2` `VERIFIED`, `r3` `UNTRIGGERED` (`AUTO:LOITER`).
- `data_link_loss` & `geofence_breach` (`20261223_214554`, `18_45_57.ulg`): `r1`/`r2`/`r3` `UNTRIGGERED` (`AUTO:LOITER` sabit; `NAV_DLL_ACT=0.0`, `GF_MAX_HOR_DIST=0.0`).

## İP-QA-03 Kapanış Notları (Parametre, İnceleme, Flight Review)
- **Parametreler:** `NAV_RCL_ACT`, `NAV_DLL_ACT`, `GF_ACTION`, `GF_MAX_HOR_DIST` koşumlarda `0.0` okundu; beklenen RTL/termination yerine `AUTO:LOITER` görülmesinin ana nedeni parametre/SITL varsayılan farkı olarak kaydedildi.
- **İki İnceleme:** 1. İnceleme (İrem — teknik/parametre): `[ ] Bekliyor` · 2. İnceleme (İkinci gözden geçiren / kapanış): `[ ] Bekliyor`.
- **ULog & Flight Review:** `fs/log/2026-12-23/18_44_10.ulg` ve `18_45_57.ulg` diskte mevcut; harici Flight Review yüklemesi yapılmadığı için olay zaman damgası `N/A (yerel ULog kanıtı)` olarak işaretlendi.
