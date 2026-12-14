# simulation/ — Çalışan simülasyon

Bu klasör sanal montaj istasyonunu içerir.

| Dosya | İçerik |
|---|---|
| `sahne.py` | MuJoCo sahnesini kurar: Franka Panda robotu (tork kontrollü), masa, pim, kare delikli blok, bilek kuvvet/tork sensörü, tepe kamerası, tutma (weld) bağlantısı |
| `mujoco_menagerie/` | Franka Panda robot modeli (depoya dahil değil, aşağıdan indirilir) |

## Robot modelini indirme

Robot modeli [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie) deposundan gelir (Apache 2.0 lisansı). Bu klasörün içinde:

```bash
cd simulation
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie.git
```

Sonuçta `simulation/mujoco_menagerie/franka_emika_panda/panda_nohand.xml` dosyası bulunmalıdır.

## Sahneyi tek başına açma

```bash
python simulation/sahne.py
```

Robot başlangıç konumunda, yerçekimi telafisi + eklem PD kontrolüyle havada durur.

## Sahne parametreleri

`sahne.py` başındaki sabitler ve `sahne_xml(bosluk, mu)` fonksiyonu ile değiştirilebilir:

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `bosluk` | 0,001 m | Delik ile pim arasındaki toplam boşluk |
| `mu` | 0,5 | Pim, delik ve masa yüzeylerinin sürtünme katsayısı |
| `PIM_YARI`, `PIM_YARI_BOY` | 10 mm, 30 mm | Pim 20 × 20 × 60 mm |
| `DELIK_DERINLIK` | 30 mm | Delik derinliği |
| `MASA_Z` | 0,20 m | Masa yüksekliği |
