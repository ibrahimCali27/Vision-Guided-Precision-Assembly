# Vision-Guided Precision Assembly with Contact-Aware Control

**Görme destekli hassas montaj ve temas farkındalıklı kontrol** — Robot Tasarımı ve Uygulamaları dersi projesi

Bir robot kolu, masada dağınık duran bir pimi kamerayla bulur, alır ve yalnızca 1 mm boşluklu bir deliğe yerleştirir. Kamera ve kalibrasyon hatası nedeniyle pim deliğe tam hizalı gelmediğinde robot, aynı hareketi tekrarlamak yerine temas kuvvetinden aldığı bilgiyle davranışını uyarlar. Proje MuJoCo fizik simülatöründe gerçekleştirilmiştir.

> **Ana sonuç:** Temas bilgisini kullanan *impedans + spiral arama* stratejisi, 3 mm'ye kadar poz hatasında 48 denemenin 48'inde başarılı oldu ve temas kuvveti 20 N'nin altında kaldı. Yalnızca pozisyon kontrolü kullanan robot 2 mm ve üzeri hatada hiçbir denemede başarılı olamadı ve parçaya yaklaşık 150 N kuvvet uyguladı.

---

## İçindekiler

1. [Proje bilgileri ve grup üyeleri](#01-proje-bilgileri-ve-grup-üyeleri)
2. [Amaç, problem tanımı ve kapsam](#02-amaç-problem-tanımı-ve-kapsam)
3. [Kullanılan yöntemler ve algoritmalar](#03-kullanılan-yöntemler-ve-algoritmalar)
4. [Yöntem seçim gerekçeleri ve alternatifler](#04-yöntem-seçim-gerekçeleri-ve-alternatifler)
5. [Sistem mimarisi ve çalışma akışı](#05-sistem-mimarisi-ve-çalışma-akışı)
6. [Geliştirme araçları ve simülasyon ortamı](#06-geliştirme-araçları-ve-simülasyon-ortamı)
7. [Kurulum ve çalıştırma](#07-kurulum-ve-çalıştırma)
8. [Test, deney, metrikler ve örnek çıktılar](#08-test-deney-metrikler-ve-örnek-çıktılar)
9. [Yol haritası ve ilerleme günlüğü](#09-yol-haritası-ve-ilerleme-günlüğü)
10. [Araştırma kaynakları ve referanslar](#10-araştırma-kaynakları-ve-referanslar)

## Klasör düzeni

| Klasör / dosya | İçerik |
|---|---|
| `README.md` | Proje tanıtımı ve takip |
| `src/` | Kaynak kodlar: kinematik, kontrol, durum makinesi (`montaj.py`), deneyler (`deney.py`) |
| `simulation/` | Çalışan simülasyon: MuJoCo sahnesi (`sahne.py`) ve robot modeli |
| `docs/` | Proje raporu ve diyagramlar |
| `results/` | Test çıktıları: ham veri, özet tablo, grafikler |
| `cv/` | Grup üyelerinin CV'leri |
| `requirements.txt` | Yazılım bağımlılıkları |
| `assets/` | README'de kullanılan görseller |
| `references/` | Araştırma kaynakları ve referanslar |

---

## 01. Proje bilgileri ve grup üyeleri

| | |
|---|---|
| **Proje adı** | Vision-Guided Precision Assembly with Contact-Aware Control |
| **Konu numarası** | [Konu no] |
| **Ders** | Robot Tasarımı ve Uygulamaları |
| **Kurum** | Bursa Uludağ Üniversitesi, Mühendislik Fakültesi, Bilgisayar Mühendisliği |
| **Dönem** | 2026–2027 Güz |

| Grup üyesi | Öğrenci no | Görev |
|---|---|---|
| Hatice Nur İbiş | 032290065 | [Görev] |
| İbrahim Çalı | 032390019 | [Görev] |

## 02. Amaç, problem tanımı ve kapsam

**Problem.** Bir üretim hücresinde robot kolu, dağınık yerleşmiş parçaları bulup toleransı dar bir montaj noktasına yerleştirmelidir. Parça pozu kameradan tahmin edilir; ancak ölçüm gürültüsü ve hand-eye kalibrasyon hatası nedeniyle ilk yaklaşmada küçük bir hizalama hatası kalır. Delik pimden yalnızca 1 mm büyük olduğundan (her yanda 0,5 mm pay), 1–2 mm'lik bir hata bile pimin deliğin kenarına çarpmasına yeter.

**Amaç.** Geometrik konumlandırma (poz tahmini, kalibrasyon, kinematik) ile temas farkındalıklı kontrolü (impedans, hibrit kuvvet/pozisyon) tek bir yürütme mantığında birleştirmek; robotun temas sırasında elde ettiği kuvvet bilgisiyle hatayı nasıl düzeltebileceğini göstermek ve farklı stratejilerin güvenilirliğini sayısal olarak karşılaştırmak.

**Kapsam.**

- Kare kesitli pim (20 × 20 × 60 mm) ve pahsız kare delik (21 × 21 × 30 mm)
- Sabit tepe kamerası (eye-to-hand), kalibrasyon ve ölçüm hatası modeli
- Üç temas stratejisinin karşılaştırılması: pozisyon kontrolü, impedans kontrolü, impedans + temas tabanlı arama
- Değişkenler: poz hatası (0–3 mm), sürtünme katsayısı (0,3 / 0,8), kalibrasyon açı hatası (0–0,5°)
- İzlenen başarısızlık türleri: hizasızlık, sıkışma, aşırı kuvvet, tekrarlanan denemeler

**Kapsam dışı:** gerçek donanım, gerçek görüntü işleme hattı (kamera ölçümü kontrollü hata ile modellendi), parmaklı tutucu fiziği, makine öğrenmesi.

## 03. Kullanılan yöntemler ve algoritmalar

| Konu | Yöntem | Kod |
|---|---|---|
| **SE(3) ve referans çerçeveleri** | Homojen dönüşümler; dünya, kamera, TCP, pim ve delik çerçeveleri; küçük açı yönelim hatası e = ½ Σ (rᵢ × rᵢ,hedef) | `montaj.py` → `rot_hata`, `Kamera.olc` |
| **Poz tahmini** | Sanal kamera: gerçek poz → kamera çerçevesi + Gauss gürültüsü (σ = 0,2 mm) → kalibrasyonla robot tabanına | `Kamera` |
| **Hand-eye kalibrasyonu** | Eye-to-hand kurulum; T_baz←kamera'ya kontrollü öteleme ve dönme hatası eklenerek etkisinin ölçülmesi | `Kamera.__init__` |
| **İleri kinematik** | MuJoCo kinematik zinciri, TCP konum/yönelimi | `Robot.tcp_p`, `tcp_R` |
| **Ters kinematik** | Jacobian tabanlı Damped Least Squares: Δq = Jᵀ(JJᵀ + λ²I)⁻¹e, λ = 0,05 | `Robot.ik` |
| **Serbest uzay hareketi** | Eklem uzayı PD + yerçekimi telafisi, min-jerk yörünge | `tork_eklem`, `eklem_git` |
| **Impedans kontrolü** | Kartezyen yay-sönümleyici: F = K(x_d − x) − Dẋ, τ = JᵀF + g(q), null-space duruş kontrolü | `tork_kartezyen` |
| **Hibrit kuvvet/pozisyon** | z ekseninde kuvvet kontrolü (8–10 N, kuvvet geri beslemeli), x–y'de pozisyon/düşük rijitlik | `_spiral_ara`, `_tak` |
| **Temas algılama** | Bilek F/T sensörü, dara alma, alçak geçiren filtre; Fz > 3 N temas | `ft_oku`, `dara`, `adim` |
| **Temas tabanlı arama** | Arşimet spirali, 0,4 mm/tur adım, r ≤ 5 mm; TCP 2 mm düşünce delik bulundu | `_spiral_ara` |
| **Başarısızlık yönetimi** | Sıkışma/hizasızlık ayrımı, geri çekilme, yanal kuvvetin tersine 0,3 mm hedef kaydırma, rijitlik ve kuvveti düşürme, en fazla 3 deneme, 60 N'de acil durma | `montaj`, `_geri_cekil` |
| **Durum makinesi** | ALGILA → YAKLAS → AL → TASI → TEMAS_ARA → ARAMA → TAKMA → BIRAK (+ GERI_CEKIL, ACIL_DUR) | `Robot.montaj` |
| **Deney** | Monte Carlo, paralel çalıştırma, tekrarlanabilir rastgele tohumlar | `deney.py` |

## 04. Yöntem seçim gerekçeleri ve alternatifler

| Karar | Seçilen | Alternatifler | Gerekçe |
|---|---|---|---|
| Simülatör | **MuJoCo** | PyBullet, Gazebo + ROS2, Isaac Sim | Temas ağırlıklı robotik için tasarlanmış, hızlı ve kararlı temas modeli; ücretsiz; Python'dan doğrudan tork kontrolü; hazır Franka Panda modeli. PyBullet'te dar toleranslı temas daha gürültülü; Gazebo/ROS2 ve Isaac Sim kurulum ve donanım açısından ağır. |
| Robot | **Franka Panda (7 eklem)** | UR5e, basit kartezyen robot | Araştırmada yaygın, gerçekçi kinematik; fazla serbestlik derecesi null-space kontrolünü göstermeye imkân verir. |
| Aktüatör tipi | **Tork kontrollü motorlar** | Hazır pozisyon aktüatörleri | Pozisyon, impedans ve hibrit kontrolün üçünü aynı altyapıyla yazabilmek için. |
| Ters kinematik | **Damped Least Squares** | Analitik IK, Jacobian pseudo-inverse | Panda için genel analitik çözüm karmaşık; DLS tekilliklere karşı dayanıklı ve kısa. |
| Temas kontrolü | **Jacobian-transpoz impedans + hibrit** | Operasyonel uzay kontrolü (Khatib), admitans kontrolü | Uygulaması basit ve şeffaf; düşük hızlarda yeterli. Ataleti şekillendirmemesi tartışmada sınırlama olarak belirtildi. |
| Arama stratejisi | **Spiral arama** | Eğik yerleştirme (tilt), rastgele arama, pekiştirmeli öğrenme | Yön bilgisi gerektirmez, adımı boşluktan küçük seçilerek deliğin atlanmaması garanti edilir; öğrenme gerektirmez. |
| Kamera modeli | **Gerçek poz + kontrollü hata** | ArUco / görüntü işleme hattı | Hatanın büyüklüğünü sistematik olarak değiştirebilmek; odak noktası temas kontrolü. |
| Tutma | **Weld kısıtı** | Parmaklı tutucu fiziği | Tutma fiziği proje odağı dışında; kayma bir hata kaynağı olarak tartışmada ele alındı. |
| Öğrenme | **Kullanılmadı** | Pekiştirmeli öğrenme, derin poz tahmini | Ödev klasik kontrol konularını istiyor; klasik yöntem şeffaf ve %100 başarı sağladı. |

## 05. Sistem mimarisi ve çalışma akışı

### Yazılım mimarisi

```mermaid
flowchart LR
    subgraph SIM["simulation/"]
        S["sahne.py<br/>robot, masa, pim, delik,<br/>kamera, F/T sensör"]
    end
    subgraph SRC["src/"]
        M["montaj.py<br/>Kamera + Robot sınıfları,<br/>kontrol, durum makinesi"]
        D["deney.py<br/>Monte Carlo deneyleri,<br/>paralel çalıştırma, grafikler"]
    end
    R[("results/<br/>CSV + grafikler")]
    S --> M --> D --> R
    M --> R
```

`Robot` sınıfı dört katmandan oluşur; üç strateji yalnızca en üst katmanda ayrışır, alt katmanlar ortaktır:

| Katman | Fonksiyonlar | Görev |
|---|---|---|
| 4. Görev | `montaj()` | Durum makinesi |
| 3. Hareket | `nokta_git`, `dogrusal_git`, `_spiral_ara`, `_tak`, `_geri_cekil` | Hazır hareketler |
| 2. Kontrol | `tork_eklem`, `tork_kartezyen` | Pozisyon / impedans / hibrit kontrol |
| 1. Temel | `ik`, `jacobian`, `ft_oku`, `adim` | Kinematik, sensör, 1 ms simülasyon adımı |

### Kontrol döngüsü (1 kHz)

Her milisaniyede: sensörleri oku → kontrolcü tork hesapla → torku uygula → fiziği 1 ms ilerlet → (10 ms'de bir) zaman, durum, TCP konumu, kuvvet/moment ve pim konumunu kaydet.

### Montaj durum makinesi

![Durum makinesi](assets/durum_makinesi.png)

- **Serbest uzay** (üst sıra): IK + eklem uzayı PD, çarpışmasız yaklaşma.
- **Temas** (alt sıra): impedans ve hibrit kontrol. Pim delik ağzının üstünde kalırsa *hizasızlık*, delik içinde 0,5 s'de 0,3 mm'den az ilerlerse *sıkışma* olarak sınıflandırılır; temas kuvveti 60 N'yi aşarsa robot acil durur.

## 06. Geliştirme araçları ve simülasyon ortamı

| Araç | Sürüm / not |
|---|---|
| Python | 3.12 |
| MuJoCo | 4.1 (Python bağlamaları) |
| NumPy, Matplotlib | Hesaplama ve grafikler |
| Robot modeli | MuJoCo Menagerie — Franka Emika Panda (`panda_nohand.xml`) |
| İşletim sistemi | Windows 11 |
| Simülasyon | 1 ms zaman adımı, `implicitfast` entegratör, 1 kHz kontrol |

**Sanal montaj istasyonu:** masa (üst yüzey z = 0,20 m), pim 20 × 20 × 60 mm (0,3 kg), 4 kutu duvardan kare delik (boşluk 1 mm, derinlik 30 mm, pahsız), bilekte 6 eksenli kuvvet/tork sensörü, masanın 1,1 m üstünde sabit kamera.

<img src="assets/kamera_gorunumu.png" width="420" alt="Tepe kamerasının görüntüsü: masa, delikli blok, pim ve robot kolu">

*Tepe kamerasının görüntüsü. Robot kolu başlangıç pozisyonunda görüşün bir kısmını kapatır; poz ölçümü kontrollü hata modeliyle yapıldığından sonuçları etkilemez.*

## 07. Kurulum ve çalıştırma

### Kurulum

```bash
git clone https://github.com/ibrahimCali27/Vision-Guided-Precision-Assembly.git
cd Vision-Guided-Precision-Assembly
pip install -r requirements.txt

# Robot modeli
cd simulation
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git
cd ..
```

Yavaş bağlantıda paketleri tek tek kurmak için: `pip install --timeout 120 --retries 10 mujoco`.

### Çalıştırma (deponun ana klasöründen)

| Komut | Ne yapar |
|---|---|
| `python simulation/sahne.py` | Sahneyi açar, robot başlangıç konumunda durur |
| `python src/montaj.py hareket` | IK testi: robot 4 noktaya gider, FK ile hata yazdırılır |
| `python src/montaj.py al` | Pimi algılar, alır ve deliğin üstüne taşır |
| `python src/montaj.py kamera` | Tepe kamerasının görüntüsünü `results/kamera.png` olarak kaydeder |
| `python src/montaj.py tak pozisyon 2` | Tam montaj, pozisyon kontrolü, 2 mm poz hatası |
| `python src/montaj.py tak impedans 2` | Tam montaj, impedans kontrolü (arama yok) |
| `python src/montaj.py tak impedans_arama 2` | Tam montaj, impedans + temas tabanlı arama |
| `python src/deney.py hizli` | Kısa deney (60 koşu), sistem testi için |
| `python src/deney.py` | Tam deney (180 koşu), `results/` klasörüne CSV ve grafikler |
| `python src/deney.py ciz` | Mevcut `results/sonuclar.csv` dosyasından grafikleri yeniden çizer |

`tak` komutları bir pencere açar, durum geçişlerini terminale yazar, sonunda sonuç tablosunu yazdırır ve `results/` klasörüne kuvvet–yükseklik–durum grafiğini kaydeder.

## 08. Test, deney, metrikler ve örnek çıktılar

### Birim testleri

| Test | Komut | Sonuç |
|---|---|---|
| Ters kinematik doğruluğu | `montaj.py hareket` | 4 hedef noktada konum hatası < 0,02 mm |
| Alma ve taşıma | `montaj.py al` | Pim tutuldu ve deliğin üstüne taşındı |
| Tek montaj (2 mm hata) | `montaj.py tak ...` | Pozisyon: aşırı kuvvet (152 N); impedans + arama: başarı (13 N, 5,3 s) |

### Deney tasarımı

| Deney | Değişkenler | Sabitler | Koşu |
|---|---|---|---|
| A | 3 strateji × poz hatası (0, 1, 2, 3 mm) × μ (0,3 / 0,8) | Boşluk 1 mm, kalibrasyon 0,1° | 6 tekrar → 144 |
| B | 2 strateji × kalibrasyon dönme hatası (0°, 0,25°, 0,5°) | Poz hatası 0, μ = 0,5 | 6 tekrar → 36 |

**Metrikler:** başarı (pim tam derinlikte ve deliğin içinde), tepe temas kuvveti [N], takma süresi [s], deneme sayısı, sıkışma sayısı, pim derinliği [mm], delik tahmin hatası ve etkin (göreli) hizalama hatası [mm], sonuç sınıfı (başarı / hizasızlık / sıkışma / aşırı kuvvet).

### Sonuçlar (Deney A, her satır 12 koşu)

| Strateji | Poz hatası | Başarı | Ort. tepe kuvvet [N] | Ort. takma süresi [s] | Başarısızlık nedeni |
|---|---|---|---|---|---|
| Pozisyon | 0 mm | %91,7 | 17,5 | 3,20 | 1 aşırı kuvvet |
| Pozisyon | 1 mm | %41,7 | 93,1 | 3,20 | 7 aşırı kuvvet |
| Pozisyon | 2 mm | %0 | 152,5 | 3,20 | 12 aşırı kuvvet |
| Pozisyon | 3 mm | %0 | 152,9 | 3,20 | 12 aşırı kuvvet |
| İmpedans | 0 mm | %83,3 | 5,0 | 2,67 | 2 hizasızlık |
| İmpedans | 1 mm | %16,7 | 3,8 | 1,66 | 10 hizasızlık |
| İmpedans | 2 mm | %0 | 3,5 | 1,40 | 12 hizasızlık |
| İmpedans | 3 mm | %0 | 3,5 | 1,42 | 12 hizasızlık |
| **İmpedans + arama** | 0 mm | **%100** | 5,4 | 2,72 | — |
| **İmpedans + arama** | 1 mm | **%100** | 11,3 | 3,87 | — |
| **İmpedans + arama** | 2 mm | **%100** | 13,5 | 5,66 | — |
| **İmpedans + arama** | 3 mm | **%100** | 15,4 | 7,88 | — |

![Başarı oranı](assets/basari_orani.png)

![Tepe kuvvet](assets/tepe_kuvvet.png)

### Önemli bulgular

- **Pozisyon kontrolünün sınırı geometriktir:** etkin hizalama hatası 0,81 mm'nin altında her koşu başarılı, 0,95 mm'nin üstünde her koşu başarısız oldu; bu, pahsız kare pim için beklenen eksen başına ±0,5 mm toleransla uyumludur.
- **Başarısızlıkta kuvvet doyuma ulaşır:** pozisyon kontrolünde başarısız koşularda temas kuvveti 140–380 N'ye çıktı (sınır 60 N).
- **Pasif uyum tek başına yetmez:** impedans kontrolü kuvveti ~4 N'de tuttu ama pahsız delikte hatayı düzeltemedi.
- **Sürtünme aramayı yavaşlatır:** başarılı aramalı koşularda ortalama süre μ = 0,3'te 4,0 s, μ = 0,8'de 6,0 s.
- **Göreli hata önemlidir (Deney B):** 0,5° kalibrasyon hatası deliğin mutlak tahminini ortalama 7,5 mm kaydırdı, ancak pim de aynı kameradan ölçüldüğü için etkin hizalama hatası 1,5 mm kaldı. Bu seviyede pozisyon kontrolü 0/6, impedans + arama 3/6 başarı elde etti.

Tüm ham veri, grafikler ve tek deneme zaman serileri için: [`results/`](results/). Ayrıntılı analiz için: [`docs/proje_raporu.pdf`](docs/proje_raporu.pdf).

### Varsayımlar ve simülasyonun sınırlamaları

Yumuşak temas modeli (küçük iç içe geçmeye izin verir), doğrusallaştırılmış sürtünme konisi, weld ile basitleştirilmiş tutma (hafif pimin bağlantıda esnemesi gözlendi; pim kütlesi ve ataleti artırılarak giderildi), gürültüsüz F/T sensörü, rijit ve pahsız parçalar, görüntü işleme yerine kontrollü hata ile modellenmiş kamera.

## 09. Yol haritası ve ilerleme günlüğü

### Yol haritası

- [x] Konu seçimi ve kapsamın belirlenmesi
- [x] Simülatör seçimi ve kurulum (MuJoCo, Franka Panda)
- [x] Montaj sahnesi: masa, pim, delik, kamera, F/T sensör
- [x] İleri ve ters kinematik, serbest uzay hareketi
- [x] Algılama ve hata modeli (gürültü, kalibrasyon hatası)
- [x] Pozisyon, impedans ve hibrit kuvvet/pozisyon kontrolcüleri
- [x] Durum makinesi, sıkışma/hizasızlık algılama, kurtarma
- [x] Monte Carlo deneyleri (180 koşu) ve grafikler
- [x] Proje raporu ve sunum
- [ ] Deliğe pah eklenerek pasif uyumun yeniden değerlendirilmesi
- [ ] Görsel servo ile aramadan önce ikinci hassas ölçüm
- [ ] Gerçek görüntü işleme (ArUco / derinlik) ile poz tahmini
- [ ] Parmaklı tutucu ve tutma kayması modeli

### İlerleme günlüğü

| Tarih | Çalışma | Sonuç / karar |
|---|---|---|
| 02.12.2026 | Konu seçimi, literatür taraması, kapsamın daraltılması | Peg-in-hole senaryosu, MuJoCo + Panda, 3 strateji karşılaştırması |
| 09.12.2026 | Kurulum (Python, MuJoCo, robot modeli) | Yavaş bağlantı nedeniyle paketler tek tek kuruldu |
| 09.12.2026 | Sahne (`sahne.py`) | Tork kontrollü robot, pim, delik, sensör, kamera |
| 09.12.2026 | Kinematik testi | İlk testte 600 mm hata: pim gövdesi robottan önce tanımlandığı için eklem indeksleri kaymıştı → sahnede sıralama düzeltildi, hata < 0,02 mm |
| 09.12.2026 | Alma ve taşıma | Başarılı |
| 09.12.2026 | İlk montaj denemeleri | Grafiklerde pimin elde esnediği görüldü (yumuşak weld) → pim kütlesi/ataleti ve weld rijitliği artırıldı. 0,5° kalibrasyon hatası ~10 mm kayma üretiyordu → varsayılan 0,1°'ye indirildi, etkin hizalama hatası metriği eklendi |
| 09.12.2026 | Düzeltilmiş montaj | 2 mm hatada pozisyon: 152 N, başarısız; impedans + arama: 13 N, başarılı |
| 09.12.2026 | Kısa deney (60 koşu) | Paralel işlemler aynı sahne dosyasını kullandığı için hata → her işleme ayrı dosya |
| 09.12.2026 | Tam deney (180 koşu) | Sonuçlar `results/` klasöründe |
| 09.12.2026 | Rapor ve sunum | `docs/` klasöründe |
| 14.12.2026 | GitHub depo düzeni | Klasör yapısı ve README |

## 10. Araştırma kaynakları ve referanslar

- Hogan, N. (1985). Impedance Control: An Approach to Manipulation, Parts I–III. *ASME J. Dyn. Syst. Meas. Control*, 107(1), 1–24.
- Raibert, M. H., Craig, J. J. (1981). Hybrid Position/Force Control of Manipulators. *ASME J. Dyn. Syst. Meas. Control*, 103(2), 126–133.
- Khatib, O. (1987). A Unified Approach for Motion and Force Control of Robot Manipulators: The Operational Space Formulation. *IEEE J. Robotics and Automation*, 3(1), 43–53.
- Whitney, D. E. (1982). Quasi-Static Assembly of Compliantly Supported Rigid Parts. *ASME J. Dyn. Syst. Meas. Control*, 104(1), 65–77.
- Tsai, R. Y., Lenz, R. K. (1989). A New Technique for Fully Autonomous and Efficient 3D Robotics Hand/Eye Calibration. *IEEE Trans. Robotics and Automation*, 5(3), 345–358.
- Lynch, K. M., Park, F. C. (2017). *Modern Robotics: Mechanics, Planning, and Control.* Cambridge University Press.
- Todorov, E., Erez, T., Tassa, Y. (2012). MuJoCo: A Physics Engine for Model-Based Control. *IEEE/RSJ IROS*, 5026–5033.
- [MuJoCo Menagerie — Franka Emika Panda](https://github.com/google-deepmind/mujoco_menagerie)

Ayrıntılı ve açıklamalı liste: [`references/`](references/README.md)
