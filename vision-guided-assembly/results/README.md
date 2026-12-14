# results/ — Test çıktıları

`python src/deney.py` ve `python src/montaj.py tak ...` komutlarının ürettiği dosyalar.

| Dosya | İçerik |
|---|---|
| `sonuclar.csv` | 180 koşunun ham verisi (her satır bir koşu) |
| `ozet_tablo.csv` | Strateji × poz hatası özeti: başarı %, ortalama tepe kuvvet, süre, başarısızlık sayıları |
| `grafik1_basari_orani.png` | Poz hatasına göre başarı oranı (Deney A) |
| `grafik2_tepe_kuvvet.png` | Tepe temas kuvveti dağılımı (Deney A) |
| `grafik3_sonuc_dagilimi.png` | Sonuç / başarısızlık nedeni dağılımı (Deney A) |
| `grafik4_kalibrasyon.png` | Kalibrasyon hatasının etkisi (Deney B) |
| `deneme_pozisyon_2mm.png` | Tek deneme: pozisyon kontrolü, 2 mm hata — kuvvet, TCP yüksekliği, durum |
| `deneme_impedans_arama_2mm.png` | Tek deneme: impedans + arama, 2 mm hata |

## `sonuclar.csv` sütunları

| Sütun | Açıklama |
|---|---|
| `deney` | A (strateji × hata × sürtünme) veya B (kalibrasyon) |
| `strateji` | `pozisyon`, `impedans`, `impedans_arama` |
| `poz_hatasi_mm` | Deliğin tahminine eklenen kontrollü hata |
| `mu`, `bosluk_mm`, `kalib_aci_derece`, `tohum` | Koşul parametreleri |
| `sonuc` | `BASARI`, `HIZASIZLIK`, `SIKISMA`, `ASIRI_KUVVET` |
| `tepe_kuvvet_N` | Takma sırasında ölçülen en büyük temas kuvveti |
| `deneme_sayisi`, `sikisma_sayisi` | Yeniden deneme ve sıkışma sayıları |
| `takma_suresi_s`, `pim_derinlik_mm` | Takma süresi ve pimin deliğe giriş derinliği |
| `delik_tahmin_hatasi_mm` | Deliğin mutlak tahmin hatası |
| `etkin_hizalama_hatasi_mm` | Pim ile delik arasındaki göreli hata |
