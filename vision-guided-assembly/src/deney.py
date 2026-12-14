"""
ADIM 8 - Deneyler ve grafikler
------------------------------
Tum kosullari pencere acmadan (hizli) calistirir, sonuclari CSV'ye yazar
ve rapor icin grafikleri uretir.

    python src/deney.py          -> tam deney (birkac dakika surer)
    python src/deney.py hizli    -> kucuk deneme (her kosulda 2 kosu), once bunu dene
    python src/deney.py ciz      -> sadece sonuclar.csv'den grafikleri yeniden ciz

Deney A: poz hatasi (0,1,2,3 mm) x surtunme (0.3, 0.8) x 3 strateji
Deney B: kalibrasyon donme hatasi (0, 0.25, 0.5 derece) x 2 strateji
"""
import csv
import os
import sys
import time
import itertools
from multiprocessing import Pool, cpu_count

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SONUC_KLASOR = os.path.join(KOK, "results")
os.makedirs(SONUC_KLASOR, exist_ok=True)


def R(dosya):
    """results/ klasorundeki dosya yolu."""
    return os.path.join(SONUC_KLASOR, dosya)


STRATEJILER = ["pozisyon", "impedans", "impedans_arama"]
ETIKET = {"pozisyon": "Pozisyon kontrolu", "impedans": "Impedans (arama yok)",
          "impedans_arama": "Impedans + temas tabanli arama"}
SONUCLAR = ["BASARI", "HIZASIZLIK", "SIKISMA", "ASIRI_KUVVET"]
ALANLAR = ["deney", "strateji", "poz_hatasi_mm", "mu", "bosluk_mm", "kalib_aci_derece", "tohum",
           "sonuc", "basari", "tepe_kuvvet_N", "asiri_kuvvet", "deneme_sayisi",
           "sikisma_sayisi", "takma_suresi_s", "pim_derinlik_mm",
           "delik_tahmin_hatasi_mm", "etkin_hizalama_hatasi_mm"]


def tek_kosu(parametre):
    from montaj import kos
    deney, strateji, hata, mu, kalib, tohum = parametre
    try:
        sonuc, _ = kos(strateji, hata, mu=mu, kalib_aci_derece=kalib, tohum=tohum)
    except Exception as e:                      # bir kosu cokerse deney durmasin
        sonuc = {"strateji": strateji, "poz_hatasi_mm": hata, "mu": mu, "tohum": tohum,
                 "sonuc": "HATA:" + type(e).__name__, "basari": False}
    sonuc["deney"] = deney
    sonuc["kalib_aci_derece"] = kalib
    return {k: sonuc.get(k, "") for k in ALANLAR}


def deney_listesi(n):
    liste, tohum = [], 1000
    for strateji, hata, mu, i in itertools.product(STRATEJILER, [0, 1, 2, 3], [0.3, 0.8], range(n)):
        liste.append(("A", strateji, hata, mu, 0.1, tohum)); tohum += 1
    for strateji, kalib, i in itertools.product(["pozisyon", "impedans_arama"],
                                                [0.0, 0.25, 0.5], range(n)):
        liste.append(("B", strateji, 0.0, 0.5, kalib, tohum)); tohum += 1
    return liste


def calistir(n):
    liste = deney_listesi(n)
    print("Toplam %d kosu, %d islemci cekirdegi kullaniliyor..." % (len(liste), cpu_count()))
    t0 = time.time()
    satirlar = []
    with Pool(max(1, cpu_count() - 1)) as havuz:
        for i, satir in enumerate(havuz.imap_unordered(tek_kosu, liste), 1):
            satirlar.append(satir)
            print("[%3d/%d] %-15s hata=%s mm mu=%s kalib=%s -> %s"
                  % (i, len(liste), satir["strateji"], satir["poz_hatasi_mm"], satir["mu"],
                     satir["kalib_aci_derece"], satir["sonuc"]))
    with open(R("sonuclar.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=ALANLAR)
        w.writeheader()
        w.writerows(satirlar)
    print("Bitti: %.1f dk. results/sonuclar.csv kaydedildi." % ((time.time() - t0) / 60))


# --------------------------------------------------------------------------
def oku():
    with open(R("sonuclar.csv"), encoding="utf-8") as f:
        satirlar = list(csv.DictReader(f))
    for s in satirlar:
        s["basari"] = s["basari"] == "True"
        for k in ["poz_hatasi_mm", "mu", "kalib_aci_derece", "tepe_kuvvet_N",
                  "takma_suresi_s", "deneme_sayisi", "etkin_hizalama_hatasi_mm"]:
            try:
                s[k] = float(s[k])
            except (ValueError, TypeError):
                s[k] = np.nan
    return satirlar


def ciz():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    S = oku()
    A = [s for s in S if s["deney"] == "A"]
    B = [s for s in S if s["deney"] == "B"]
    hatalar = sorted({s["poz_hatasi_mm"] for s in A})
    renk = {"pozisyon": "#d62728", "impedans": "#ff7f0e", "impedans_arama": "#2ca02c"}

    # 1) Basari orani - poz hatasi
    fig, ax = plt.subplots(figsize=(7, 4.5))
    for st in STRATEJILER:
        for mu, cizgi in [(0.3, "-"), (0.8, "--")]:
            y = [100 * np.mean([s["basari"] for s in A if s["strateji"] == st
                                and s["poz_hatasi_mm"] == h and s["mu"] == mu] or [0]) for h in hatalar]
            ax.plot(hatalar, y, cizgi, marker="o", color=renk[st],
                    label="%s, mu=%.1f" % (ETIKET[st], mu))
    ax.set_xlabel("Delik poz tahmini hatasi [mm]  (bosluk = 1 mm)")
    ax.set_ylabel("Basari orani [%]")
    ax.set_ylim(-5, 105); ax.grid(alpha=0.3); ax.legend(fontsize=8)
    ax.set_title("Poz hatasina gore montaj basarisi")
    fig.tight_layout(); fig.savefig(R("grafik1_basari_orani.png"), dpi=150); plt.close(fig)

    # 2) Tepe kuvvet
    fig, ax = plt.subplots(figsize=(8, 4.5))
    w = 0.25
    for i, st in enumerate(STRATEJILER):
        veri = [[s["tepe_kuvvet_N"] for s in A if s["strateji"] == st and s["poz_hatasi_mm"] == h
                 and not np.isnan(s["tepe_kuvvet_N"])] or [0] for h in hatalar]
        bp = ax.boxplot(veri, positions=np.arange(len(hatalar)) + (i - 1) * w, widths=w * 0.9,
                        patch_artist=True)
        for b in bp["boxes"]:
            b.set_facecolor(renk[st]); b.set_alpha(0.6)
        ax.plot([], [], "s", color=renk[st], label=ETIKET[st])
    ax.axhline(60, color="k", ls=":", label="Kuvvet limiti (60 N)")
    ax.set_xticks(range(len(hatalar))); ax.set_xticklabels(["%g mm" % h for h in hatalar])
    ax.set_xlabel("Delik poz tahmini hatasi"); ax.set_ylabel("Tepe temas kuvveti [N]")
    ax.set_yscale("log"); ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=8)
    ax.set_title("Montaj sirasinda olusan en buyuk temas kuvveti")
    fig.tight_layout(); fig.savefig(R("grafik2_tepe_kuvvet.png"), dpi=150); plt.close(fig)

    # 3) Sonuc kategorileri
    fig, ax = plt.subplots(figsize=(7, 4.5))
    srenk = {"BASARI": "#2ca02c", "HIZASIZLIK": "#1f77b4", "SIKISMA": "#9467bd", "ASIRI_KUVVET": "#d62728"}
    alt = np.zeros(len(STRATEJILER))
    for so in SONUCLAR:
        y = np.array([100 * np.mean([s["sonuc"] == so for s in A if s["strateji"] == st] or [0])
                      for st in STRATEJILER])
        ax.bar([ETIKET[st] for st in STRATEJILER], y, bottom=alt, color=srenk[so], label=so)
        alt += y
    ax.set_ylabel("Kosularin yuzdesi [%]"); ax.legend(fontsize=8)
    ax.set_title("Sonuc / basarisizlik nedeni dagilimi (Deney A, tum kosullar)")
    plt.setp(ax.get_xticklabels(), fontsize=8)
    fig.tight_layout(); fig.savefig(R("grafik3_sonuc_dagilimi.png"), dpi=150); plt.close(fig)

    # 4) Kalibrasyon hatasi
    if B:
        kal = sorted({s["kalib_aci_derece"] for s in B})
        fig, ax = plt.subplots(1, 2, figsize=(10, 4))
        for st in ["pozisyon", "impedans_arama"]:
            y = [100 * np.mean([s["basari"] for s in B if s["strateji"] == st
                                and s["kalib_aci_derece"] == k] or [0]) for k in kal]
            e = [np.mean([s["etkin_hizalama_hatasi_mm"] for s in B if s["strateji"] == st
                          and s["kalib_aci_derece"] == k] or [0]) for k in kal]
            ax[0].plot(kal, y, marker="o", color=renk[st], label=ETIKET[st])
            ax[1].plot(kal, e, marker="o", color=renk[st], label=ETIKET[st])
        ax[0].set_xlabel("Hand-eye kalibrasyon donme hatasi [derece]"); ax[0].set_ylabel("Basari [%]")
        ax[1].set_xlabel("Hand-eye kalibrasyon donme hatasi [derece]")
        ax[1].set_ylabel("Ortalama etkin hizalama hatasi [mm]")
        for a in ax:
            a.grid(alpha=0.3); a.legend(fontsize=8)
        fig.suptitle("Kalibrasyon hatasinin etkisi (Deney B)")
        fig.tight_layout(); fig.savefig(R("grafik4_kalibrasyon.png"), dpi=150); plt.close(fig)

    # 5) Ozet tablo
    with open(R("ozet_tablo.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["strateji", "poz_hatasi_mm", "kosu", "basari_%", "ort_tepe_kuvvet_N",
                    "ort_takma_suresi_s", "ort_deneme", "hizasizlik", "sikisma", "asiri_kuvvet"])
        for st, h in itertools.product(STRATEJILER, hatalar):
            g = [s for s in A if s["strateji"] == st and s["poz_hatasi_mm"] == h]
            if not g:
                continue
            satir = [st, h, len(g), round(100 * np.mean([s["basari"] for s in g]), 1),
                     round(np.nanmean([s["tepe_kuvvet_N"] for s in g]), 1),
                     round(np.nanmean([s["takma_suresi_s"] for s in g]), 2),
                     round(np.nanmean([s["deneme_sayisi"] for s in g]), 2)]
            satir = [float(x) if isinstance(x, np.floating) else x for x in satir]
            satir += [sum(s["sonuc"] == k for s in g) for k in ["HIZASIZLIK", "SIKISMA", "ASIRI_KUVVET"]]
            w.writerow(satir)
            print(satir)
    print("Grafikler ve ozet_tablo.csv kaydedildi.")


if __name__ == "__main__":
    mod = sys.argv[1] if len(sys.argv) > 1 else "tam"
    if mod == "ciz":
        ciz()
    else:
        calistir(2 if mod == "hizli" else 6)
        ciz()
