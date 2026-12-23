# İP-QA-05 · Kilitlenme Kural Motoru

- **Kart:** İP-QA-05
- **Sahip:** Fadwa
- **İnceleyen:** İrem

## Şema
`tespit kaydı → kurallar → geçerli/geçersiz`

## Dosyalar
- `lock_rules_spec.py`: Şartname eşikleri ve madde referansları
- `lock_rule_engine.py`: Kural değerlendirme motoru
- `test_lock_rule_engine.py`: `pytest` parametrize testleri

## Belirsiz Noktalar
- Sunucu zaman damgası ile kare kaybı (`frame drop`) toleransı şartnamede sayısal olarak tanımlı değil.
- Kilitlenme dörtgeninin AV sınırına kısmi temas etmesinde merkez koordinat mı yoksa tüm kutu mu esas alınacak, netleştirilmeli.
- Kenar piksel kalınlığı (`≤3 px`) ve çözünürlük kontrollerinde ölçekleme/crop uygulanmışsa hangi aşamanın ölçüleceği netleşmeli.
