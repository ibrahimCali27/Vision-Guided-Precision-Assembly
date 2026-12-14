"""
Vision-Guided Precision Assembly with Contact-Aware Control
============================================================
Bu dosya projenin butun "beynini" icerir:

  * Ileri kinematik (FK) ve Jacobian      -> MuJoCo'dan okunur
  * Ters kinematik (IK)                    -> Damped Least Squares (DLS)
  * Sanal kamera + hand-eye kalibrasyon hatasi  (SE(3) donusum zinciri)
  * Kontrolculer:
        - eklem uzayi PD + yercekimi telafisi  (serbest uzay hareketi)
        - Kartezyen impedans kontrolu          (tau = J^T F)
        - hibrit kuvvet/pozisyon (z: kuvvet, x-y: pozisyon/impedans)
  * Kuvvet/tork sensoru ile temas algilama
  * Montaj durum makinesi ve 3 temas stratejisi:
        "pozisyon"        : sadece katı pozisyon kontrolu (baseline)
        "impedans"        : esnek (impedans) kontrol, arama yok
        "impedans_arama"  : impedans + spiral arama + sikisma/hizasizlikta yeniden deneme

Kullanim (deponun ana klasorunde):
    python src/montaj.py hareket                  -> ADIM 3: IK ile robotu noktalara gotur
    python src/montaj.py al                       -> ADIM 4: pimi al, deligin ustune tasi
    python src/montaj.py kamera                   -> kamera goruntusunu kamera.png olarak kaydet
    python src/montaj.py tak pozisyon 2           -> ADIM 6-7: tam montaj (strateji, poz hatasi mm)
    python src/montaj.py tak impedans_arama 2
"""
import os
import sys
import time
import numpy as np
import mujoco

# Depo duzeni: src/ (bu dosya), simulation/ (sahne + robot modeli), results/ (ciktilar)
KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(KOK, "simulation"))
SONUC_KLASOR = os.path.join(KOK, "results")
os.makedirs(SONUC_KLASOR, exist_ok=True)

from sahne import (sahne_yukle, EV_KONUMU, MASA_Z, PIM_YARI_BOY,
                   DELIK_DERINLIK, PIM_BASLANGIC)

DT = 0.001
DURUMLAR = ["BASLA", "ALGILA", "YAKLAS", "AL", "TASI", "TEMAS_ARA", "ARAMA",
            "TAKMA", "TAKMA_POZ", "GERI_CEKIL", "BIRAK", "BITTI", "ACIL_DUR"]


class PencereKapandi(Exception):
    pass


class AsiriKuvvet(Exception):
    pass


# --------------------------------------------------------------------------
# Yardimci matematik (SE(3) / SO(3))
# --------------------------------------------------------------------------
def rot_hata(R, R_d):
    """R'yi R_d'ye cevirecek kucuk donme vektoru (dunya cercevesinde)."""
    return 0.5 * (np.cross(R[:, 0], R_d[:, 0]) +
                  np.cross(R[:, 1], R_d[:, 1]) +
                  np.cross(R[:, 2], R_d[:, 2]))


def eksen_aci_matris(eksen, aci):
    """Rodrigues formulu: eksen etrafinda aci kadar donme matrisi."""
    eksen = np.asarray(eksen, float)
    eksen = eksen / np.linalg.norm(eksen)
    K = np.array([[0, -eksen[2], eksen[1]],
                  [eksen[2], 0, -eksen[0]],
                  [-eksen[1], eksen[0], 0]])
    return np.eye(3) + np.sin(aci) * K + (1 - np.cos(aci)) * K @ K


def min_jerk(s):
    s = min(max(s, 0.0), 1.0)
    return 10 * s**3 - 15 * s**4 + 6 * s**5


# --------------------------------------------------------------------------
# Sanal kamera: T_baz_kamera * p_kamera
# --------------------------------------------------------------------------
class Kamera:
    """Gercek kamera pozu sahnede sabit. Robotun 'bildigi' kamera pozu ise
    hand-eye kalibrasyonundan gelir ve hatali olabilir.
      gurultu_mm        : her olcume eklenen rastgele gurultu (standart sapma)
      kalib_oteleme_mm  : kalibrasyonun oteleme hatasi (sabit, rastgele yonde)
      kalib_aci_derece  : kalibrasyonun donme hatasi (sabit, rastgele eksende)
    """

    def __init__(self, model, rng, gurultu_mm=0.3, kalib_oteleme_mm=0.0, kalib_aci_derece=0.0):
        cid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "ust_kamera")
        self.rng = rng
        self.sigma = gurultu_mm / 1000.0
        # Gercek T_baz_kamera (robot tabani dunya orijininde)
        self.t_gercek = model.cam_pos[cid].copy()
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, model.cam_quat[cid])
        self.R_gercek = R.reshape(3, 3)
        # Kalibrasyonla bulunmus (hatali) T_baz_kamera
        yon = rng.normal(size=3)
        yon /= np.linalg.norm(yon)
        R_hata = eksen_aci_matris(rng.normal(size=3), np.radians(kalib_aci_derece))
        self.R_kalib = R_hata @ self.R_gercek
        self.t_kalib = self.t_gercek + yon * kalib_oteleme_mm / 1000.0

    def olc(self, p_dunya):
        """Kameranin gordugu nokta (kamera cercevesinde) + gurultu,
        sonra robotun bildigi kalibrasyonla robot tabanina cevrilir."""
        p_kamera = self.R_gercek.T @ (np.asarray(p_dunya) - self.t_gercek)
        p_kamera = p_kamera + self.rng.normal(0.0, self.sigma, 3)
        return self.R_kalib @ p_kamera + self.t_kalib


# --------------------------------------------------------------------------
# Robot
# --------------------------------------------------------------------------
class Robot:
    def __init__(self, model, data, viewer=None, hiz=1.0, kuvvet_limiti=60.0):
        self.m, self.d = model, data
        self.viewer, self.hiz = viewer, hiz
        ad = lambda tip, isim: mujoco.mj_name2id(model, tip, isim)
        O = mujoco.mjtObj
        self.tcp = ad(O.mjOBJ_SITE, "tcp")
        self.ft = ad(O.mjOBJ_SITE, "ft_site")
        self.delik_site = ad(O.mjOBJ_SITE, "delik_merkez")
        self.pim_ust_site = ad(O.mjOBJ_SITE, "pim_ust")
        self.pim = ad(O.mjOBJ_BODY, "pim")
        self.tutucu = ad(O.mjOBJ_BODY, "tutucu")
        self.eq = ad(O.mjOBJ_EQUALITY, "tutma")
        self.f_adr = model.sensor_adr[ad(O.mjOBJ_SENSOR, "ft_kuvvet")]
        self.t_adr = model.sensor_adr[ad(O.mjOBJ_SENSOR, "ft_tork")]
        self.tork_lim = model.actuator_ctrlrange[:7, 1].copy()
        self.q_alt = model.jnt_range[:7, 0].copy()
        self.q_ust = model.jnt_range[:7, 1].copy()
        self.jacp = np.zeros((3, model.nv))
        self.jacr = np.zeros((3, model.nv))
        self.ik_data = mujoco.MjData(model)
        self.q_ev = np.array(EV_KONUMU)

        # Hedef alet yonelimi: z ekseni asagi, yaw ev konumundaki gibi
        mujoco.mj_forward(model, data)
        R = data.site_xmat[self.tcp].reshape(3, 3)
        z = np.array([0, 0, -1.0])
        x = R[:, 0] - z * (R[:, 0] @ z)
        x /= np.linalg.norm(x)
        self.R_hedef = np.column_stack([x, np.cross(z, x), z])

        # Eklem PD kazanclari
        self.Kp_q = np.array([600, 600, 600, 600, 250, 150, 100.0])
        self.Kd_q = np.array([50, 50, 50, 50, 20, 15, 10.0])
        self.q_ref = data.qpos[:7].copy()

        # Kuvvet sensoru
        self.F0 = np.zeros(3)
        self.T0 = np.zeros(3)
        self.F = np.zeros(3)
        self.T = np.zeros(3)
        self.olcum_aktif = False
        self.tepe_kuvvet = 0.0
        self.kuvvet_limiti = kuvvet_limiti
        self.asiri_kuvvet = False
        self.acil_durdur = False   # True ise limit asilinca AsiriKuvvet firlatilir

        self.durum = "BASLA"
        self.olaylar = []
        self.log = []
        self.sayac = 0
        self.t0_duvar = time.time()
        self.t0_sim = data.time

    # ---------------- FK / Jacobian ----------------
    def tcp_p(self):
        return self.d.site_xpos[self.tcp].copy()

    def tcp_R(self):
        return self.d.site_xmat[self.tcp].reshape(3, 3).copy()

    def jacobian(self, d=None):
        d = self.d if d is None else d
        mujoco.mj_jacSite(self.m, d, self.jacp, self.jacr, self.tcp)
        return np.vstack([self.jacp[:, :7], self.jacr[:, :7]])

    # ---------------- IK (Damped Least Squares) ----------------
    def ik(self, p_hedef, R_hedef=None, iter_sayisi=300, tol=1e-5, lam=0.05):
        R_hedef = self.R_hedef if R_hedef is None else R_hedef
        d = self.ik_data
        d.qpos[:] = self.d.qpos
        for _ in range(iter_sayisi):
            mujoco.mj_kinematics(self.m, d)
            mujoco.mj_comPos(self.m, d)
            p = d.site_xpos[self.tcp]
            R = d.site_xmat[self.tcp].reshape(3, 3)
            e = np.hstack([p_hedef - p, rot_hata(R, R_hedef)])
            if np.linalg.norm(e) < tol:
                break
            J = self.jacobian(d)
            dq = J.T @ np.linalg.solve(J @ J.T + lam**2 * np.eye(6), e)
            d.qpos[:7] = np.clip(d.qpos[:7] + dq, self.q_alt, self.q_ust)
        return d.qpos[:7].copy(), float(np.linalg.norm(e))

    # ---------------- Sensor ----------------
    def ft_oku(self):
        """Ortamin pime uyguladigi kuvvet/tork (dunya cercevesi, dara alinmis)."""
        R = self.d.site_xmat[self.ft].reshape(3, 3)
        f = R @ self.d.sensordata[self.f_adr:self.f_adr + 3]
        t = R @ self.d.sensordata[self.t_adr:self.t_adr + 3]
        return f, t

    def dara(self):
        f, t = self.ft_oku()
        self.F0, self.T0 = f.copy(), t.copy()
        self.F[:] = 0
        self.T[:] = 0

    # ---------------- Kontrolculer ----------------
    def tork_eklem(self, q_d):
        q, dq = self.d.qpos[:7], self.d.qvel[:7]
        return self.d.qfrc_bias[:7] + self.Kp_q * (q_d - q) - self.Kd_q * dq

    def tork_kartezyen(self, p_d, Kp, Kr, F_ek=None, Dp=None, Dr=None):
        """Kartezyen impedans: F = Kp(p_d-p) - Dp v + F_ek ;  tau = J^T [F; M]"""
        Kp = np.asarray(Kp, float)
        Kr = np.asarray(Kr, float)
        Dp = 2 * 0.7 * np.sqrt(Kp * 2.0) + 15 if Dp is None else np.asarray(Dp, float)
        Dr = np.maximum(2 * 0.7 * np.sqrt(Kr * 0.05), 1.5) if Dr is None else Dr
        q, dq = self.d.qpos[:7], self.d.qvel[:7]
        J = self.jacobian()
        v = J @ dq
        F = Kp * (p_d - self.tcp_p()) - Dp * v[:3]
        if F_ek is not None:
            F = F + F_ek
        M = Kr * rot_hata(self.tcp_R(), self.R_hedef) - Dr * v[3:]
        tau = J.T @ np.hstack([F, M]) + self.d.qfrc_bias[:7]
        # Bos uzay (null-space): fazla serbestlik derecesi ile ev durusunu koru
        N = np.eye(7) - J.T @ np.linalg.pinv(J).T
        tau += N @ (10.0 * (self.q_ev - q) - 1.0 * dq)
        return tau

    # ---------------- Simulasyon adimi ----------------
    def adim(self, tau):
        self.d.ctrl[:] = np.clip(tau, -self.tork_lim, self.tork_lim)
        mujoco.mj_step(self.m, self.d)
        self.sayac += 1
        f, t = self.ft_oku()
        self.F = 0.9 * self.F + 0.1 * (-(f - self.F0))
        self.T = 0.9 * self.T + 0.1 * (-(t - self.T0))
        if self.olcum_aktif:
            k = float(np.linalg.norm(self.F))
            self.tepe_kuvvet = max(self.tepe_kuvvet, k)
            if k > self.kuvvet_limiti and not self.asiri_kuvvet:
                self.asiri_kuvvet = True
                self.olay("ASIRI_KUVVET %.1f N" % k)
                if self.acil_durdur:
                    raise AsiriKuvvet()
        if self.sayac % 10 == 0:
            p = self.tcp_p()
            self.log.append([self.d.time, DURUMLAR.index(self.durum), *p, *self.F, *self.T,
                             *self.d.xpos[self.pim]])
        if self.viewer is not None and self.sayac % 16 == 0:
            if not self.viewer.is_running():
                raise PencereKapandi()
            self.viewer.sync()
            hedef = (self.d.time - self.t0_sim) / self.hiz
            fark = hedef - (time.time() - self.t0_duvar)
            if fark > 0:
                time.sleep(fark)

    def durum_ayarla(self, yeni):
        self.durum = yeni
        self.olay(yeni)

    def olay(self, metin):
        self.olaylar.append((round(self.d.time, 3), metin))
        if self.viewer is not None:
            print("[%.2f s] %s" % (self.d.time, metin))

    # ---------------- Hareket ilkelleri ----------------
    def bekle(self, sure, tau_fn=None):
        tau_fn = tau_fn or (lambda: self.tork_eklem(self.q_ref))
        for _ in range(int(sure / DT)):
            self.adim(tau_fn())

    def eklem_git(self, q_hedef, sure):
        q0 = self.d.qpos[:7].copy()
        n = int(sure / DT)
        for k in range(n):
            self.q_ref = q0 + min_jerk(k / n) * (q_hedef - q0)
            self.adim(self.tork_eklem(self.q_ref))
        self.q_ref = q_hedef.copy()
        self.bekle(0.3)

    def nokta_git(self, p_hedef, sure=2.0):
        """Serbest uzay: IK ile eklem hedefi bul, eklem uzayinda git."""
        q_h, hata = self.ik(p_hedef)
        if hata > 1e-3:
            self.olay("UYARI: IK tam cozulemedi (hata %.4f)" % hata)
        self.eklem_git(q_h, sure)

    def dogrusal_git(self, p_hedef, sure=1.0, K=5000.0, Kr=100.0):
        """Kartezyen duz cizgi hareketi (katı Kartezyen kontrol)."""
        p0 = self.tcp_p()
        n = int(sure / DT)
        for k in range(n):
            p_d = p0 + min_jerk(k / n) * (p_hedef - p0)
            self.adim(self.tork_kartezyen(p_d, [K] * 3, [Kr] * 3))
        for _ in range(200):
            self.adim(self.tork_kartezyen(p_hedef, [K] * 3, [Kr] * 3))
        self.q_ref = self.d.qpos[:7].copy()

    # ---------------- Tutucu ----------------
    def tut(self):
        x1, x2 = self.d.xpos[self.tutucu], self.d.xpos[self.pim]
        R1 = self.d.xmat[self.tutucu].reshape(3, 3)
        q1_ters = np.zeros(4)
        mujoco.mju_negQuat(q1_ters, self.d.xquat[self.tutucu])
        q_rel = np.zeros(4)
        mujoco.mju_mulQuat(q_rel, q1_ters, self.d.xquat[self.pim])
        self.m.eq_data[self.eq, 0:3] = 0.0
        self.m.eq_data[self.eq, 3:6] = R1.T @ (x2 - x1)
        self.m.eq_data[self.eq, 6:10] = q_rel
        self.m.eq_data[self.eq, 10] = 1.0
        self.d.eq_active[self.eq] = 1

    def birak(self):
        self.d.eq_active[self.eq] = 0

    # ---------------- Montaj dongusu ----------------
    def montaj(self, kamera, strateji="impedans_arama", poz_hatasi_mm=0.0, rng=None,
               F_it=8.0, max_deneme=3):
        rng = rng or np.random.default_rng()
        sonuc = {"strateji": strateji, "poz_hatasi_mm": poz_hatasi_mm}

        # 1) ALGILA: kamera ile pim ve delik pozunu tahmin et
        self.durum_ayarla("ALGILA")
        pim_ust = kamera.olc(self.d.site_xpos[self.pim_ust_site])
        delik = kamera.olc(self.d.site_xpos[self.delik_site])
        aci = rng.uniform(0, 2 * np.pi)
        delik[:2] += poz_hatasi_mm / 1000.0 * np.array([np.cos(aci), np.sin(aci)])
        # Etkin hizalama hatasi: pim elde nereye oturdu + delik nerede sanildi.
        # (Kalibrasyon hatasinin ortak kismi pim ve delik icin ayni oldugundan kismen birbirini goturur.)
        pim_hata = pim_ust[:2] - self.d.site_xpos[self.pim_ust_site][:2]
        delik_hata = delik[:2] - self.d.site_xpos[self.delik_site][:2]
        sonuc["delik_tahmin_hatasi_mm"] = round(1000 * float(np.linalg.norm(delik_hata)), 2)
        sonuc["etkin_hizalama_hatasi_mm"] = round(1000 * float(np.linalg.norm(delik_hata - pim_hata)), 2)

        # 2) YAKLAS + 3) AL
        self.durum_ayarla("YAKLAS")
        self.nokta_git(pim_ust + [0, 0, 0.10], 2.0)
        self.durum_ayarla("AL")
        self.dogrusal_git(pim_ust, 1.0)
        self.tut()
        self.bekle(0.2, lambda: self.tork_kartezyen(pim_ust, [5000] * 3, [100] * 3))
        self.dogrusal_git(pim_ust + [0, 0, 0.12], 1.0)

        # 4) TASI: deligin ustune (pim alti, delik ustunden 3 cm yukarda)
        self.durum_ayarla("TASI")
        z_delik_ust = delik[2] + DELIK_DERINLIK          # delik agzi
        z_tam = delik[2] + 2 * PIM_YARI_BOY               # tam takildiginda TCP yuksekligi
        z_agiz = z_delik_ust + 2 * PIM_YARI_BOY           # pim alti delik agzinda iken TCP
        ust = np.array([delik[0], delik[1], z_agiz + 0.03])
        self.nokta_git(ust, 2.0)
        self.dogrusal_git(ust, 0.3)
        self.bekle(0.3, lambda: self.tork_kartezyen(ust, [5000] * 3, [100] * 3))
        self.dara()
        self.olcum_aktif = True
        t_basla = self.d.time

        # 5) TAKMA
        deneme, sikisma = 0, 0
        try:
            if strateji == "pozisyon":
                self.acil_durdur = False
                self.durum_ayarla("TAKMA_POZ")
                alt = np.array([delik[0], delik[1], z_tam])
                self.dogrusal_git(alt, 2.0, K=5000.0, Kr=100.0)
                self.bekle(1.0, lambda: self.tork_kartezyen(alt, [5000] * 3, [100] * 3))
                deneme = 1
            else:
                self.acil_durdur = True
                hedef_xy = delik[:2].copy()
                # TEMAS_ARA: esnek sekilde yavasca in, temas olunca dur
                self.durum_ayarla("TEMAS_ARA")
                p_d = ust.copy()
                while p_d[2] > z_tam - 0.005:
                    p_d[2] -= 0.02 * DT          # 2 cm/s
                    self.adim(self.tork_kartezyen(p_d, [800, 800, 800], [60] * 3))
                    if self.F[2] > 3.0:
                        break
                self.olay("Temas: Fz=%.1f N, TCP z=%.4f" % (self.F[2], self.tcp_p()[2]))

                while deneme < max_deneme:
                    deneme += 1
                    # Pim hala delik agzinin ustunde mi? -> hizasizlik
                    if self.tcp_p()[2] > z_agiz - 0.002:
                        if strateji != "impedans_arama":
                            self.olay("HIZASIZLIK (arama yok)")
                            break
                        bulundu = self._spiral_ara(hedef_xy, F_it)
                        if not bulundu:
                            self.olay("HIZASIZLIK: arama basarisiz")
                            self._geri_cekil(hedef_xy, z_agiz + 0.01)
                            continue
                        hedef_xy = self.tcp_p()[:2].copy()
                    durum = self._tak(hedef_xy, F_it, z_tam, z_agiz,
                                      yumusak=(sikisma > 0))
                    if durum == "BASARI":
                        break
                    if durum == "SIKISMA":
                        sikisma += 1
                        if strateji != "impedans_arama":
                            break
                        # Temastan ogren: yanal kuvvetin tersine dogru hedefi kaydir
                        Fxy = self.F[:2].copy()
                        if np.linalg.norm(Fxy) > 0.5:
                            hedef_xy += 0.0003 * Fxy / np.linalg.norm(Fxy)
                        self._geri_cekil(hedef_xy, self.tcp_p()[2] + 0.005)
                    elif durum == "HIZASIZLIK":
                        if strateji != "impedans_arama":
                            break
        except AsiriKuvvet:
            self.durum_ayarla("ACIL_DUR")
            self._geri_cekil(self.tcp_p()[:2], self.tcp_p()[2] + 0.03, K=2000)

        sonuc["takma_suresi_s"] = self.d.time - t_basla
        self.olcum_aktif = False

        # 6) Degerlendirme (gercek pim pozu ile)
        pim_alt_z = self.d.xpos[self.pim][2] - PIM_YARI_BOY
        xy_fark = np.linalg.norm(self.d.xpos[self.pim][:2] - self.d.site_xpos[self.delik_site][:2])
        basari = (pim_alt_z < MASA_Z + 0.003) and (xy_fark < 0.003)
        sonuc.update({
            "basari": bool(basari),
            "tepe_kuvvet_N": round(self.tepe_kuvvet, 2),
            "asiri_kuvvet": bool(self.asiri_kuvvet),
            "deneme_sayisi": deneme,
            "sikisma_sayisi": sikisma,
            "pim_derinlik_mm": round(1000 * (MASA_Z + DELIK_DERINLIK - pim_alt_z), 2),
        })
        if basari:
            sonuc["sonuc"] = "BASARI"
        elif self.asiri_kuvvet:
            sonuc["sonuc"] = "ASIRI_KUVVET"
        elif pim_alt_z < MASA_Z + DELIK_DERINLIK - 0.002:
            sonuc["sonuc"] = "SIKISMA"
        else:
            sonuc["sonuc"] = "HIZASIZLIK"

        # 7) BIRAK ve yukari cekil
        self.durum_ayarla("BIRAK")
        self.birak()
        self.dogrusal_git(self.tcp_p() + [0, 0, 0.08], 1.0, K=2000)
        self.durum_ayarla("BITTI")
        self.olay("SONUC: %s" % sonuc["sonuc"])
        return sonuc

    # ---- yardimci adimlar ----
    def _spiral_ara(self, merkez, F_it, adim_mm=0.4, r_max_mm=5.0, hiz=0.015):
        """Hibrit kontrol: z ekseninde sabit itme kuvveti, x-y'de spiral pozisyon."""
        self.durum_ayarla("ARAMA")
        z0 = self.tcp_p()[2]
        aci, r = 0.0, 0.0
        while r < r_max_mm / 1000.0:
            r = adim_mm / 1000.0 * aci / (2 * np.pi)
            aci += hiz / max(r, 0.0005) * DT
            p_d = np.array([merkez[0] + r * np.cos(aci), merkez[1] + r * np.sin(aci), 0.0])
            F_ek = np.array([0, 0, -F_it - 0.5 * (F_it - self.F[2])])
            self.adim(self.tork_kartezyen(p_d, [3000, 3000, 0], [60] * 3, F_ek=F_ek,
                                          Dp=[100, 100, 120]))
            if self.tcp_p()[2] < z0 - 0.002:
                self.olay("Delik bulundu: r=%.2f mm" % (1000 * r))
                return True
        return False

    def _tak(self, hedef_xy, F_it, z_tam, z_agiz, yumusak=False, max_sure=4.0):
        """Hibrit kuvvet/pozisyon: z'de kuvvet kontrolu, x-y'de dusuk rijitlik."""
        self.durum_ayarla("TAKMA")
        Kxy = 150.0 if yumusak else 300.0
        Kr = 15.0 if yumusak else 40.0
        F_hedef = 0.6 * F_it if yumusak else F_it
        p_d = np.array([hedef_xy[0], hedef_xy[1], 0.0])
        z_once, t_once = self.tcp_p()[2], self.d.time
        t_bas = self.d.time
        while self.d.time - t_bas < max_sure:
            F_ek = np.array([0, 0, -F_hedef - 0.5 * (F_hedef - self.F[2])])
            self.adim(self.tork_kartezyen(p_d, [Kxy, Kxy, 0], [Kr] * 3, F_ek=F_ek,
                                          Dp=[40, 40, 120]))
            z = self.tcp_p()[2]
            if z < z_tam + 0.002:
                self.olay("Takildi")
                return "BASARI"
            if self.d.time - t_once > 0.5:
                if z_once - z < 0.0003:           # 0.5 s'de 0.3 mm'den az ilerleme
                    if z > z_agiz - 0.002:
                        self.olay("HIZASIZLIK: pim delik agzinda duruyor")
                        return "HIZASIZLIK"
                    self.olay("SIKISMA: Fz=%.1f N, Mx=%.2f, My=%.2f Nm" %
                              (self.F[2], self.T[0], self.T[1]))
                    return "SIKISMA"
                z_once, t_once = z, self.d.time
        return "SIKISMA"

    def _geri_cekil(self, xy, z, K=3000.0):
        self.durum_ayarla("GERI_CEKIL")
        hedef = np.array([xy[0], xy[1], z])
        p0 = self.tcp_p()
        for k in range(400):
            p_d = p0 + min_jerk(k / 400) * (hedef - p0)
            self.adim(self.tork_kartezyen(p_d, [K] * 3, [60] * 3))


# --------------------------------------------------------------------------
# Kurulum yardimcilari
# --------------------------------------------------------------------------
def pimi_yerlestir(model, data, rng, dagilim=0.05):
    """Pimi masada rastgele bir yere koy (dagilim: +/- metre)."""
    x = PIM_BASLANGIC[0] + rng.uniform(-dagilim, dagilim)
    y = PIM_BASLANGIC[1] + rng.uniform(-dagilim, dagilim)
    data.qpos[7:10] = [x, y, MASA_Z + PIM_YARI_BOY + 0.001]
    data.qpos[10:14] = [1, 0, 0, 0]
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)


def kos(strateji="impedans_arama", poz_hatasi_mm=0.0, bosluk=0.001, mu=0.5,
        gurultu_mm=0.2, kalib_oteleme_mm=1.0, kalib_aci_derece=0.1, tohum=0,
        viewer=None, model_data=None):
    rng = np.random.default_rng(tohum)
    model, data = model_data or sahne_yukle(bosluk, mu)
    pimi_yerlestir(model, data, rng)
    robot = Robot(model, data, viewer=viewer)
    robot.bekle(0.5)                                  # pim masaya otursun
    kamera = Kamera(model, rng, gurultu_mm, kalib_oteleme_mm, kalib_aci_derece)
    sonuc = robot.montaj(kamera, strateji, poz_hatasi_mm, rng)
    sonuc.update({"bosluk_mm": bosluk * 1000, "mu": mu, "tohum": tohum})
    return sonuc, robot


# --------------------------------------------------------------------------
# Demolar
# --------------------------------------------------------------------------
def _pencere_acik_tut(robot):
    try:
        while robot.viewer.is_running():
            robot.adim(robot.tork_eklem(robot.q_ref))
    except PencereKapandi:
        pass


def demo_hareket():
    import mujoco.viewer
    model, data = sahne_yukle()
    with mujoco.viewer.launch_passive(model, data) as v:
        r = Robot(model, data, viewer=v)
        noktalar = [[0.45, -0.15, 0.45], [0.55, 0.15, 0.45], [0.50, 0.0, 0.35], [0.40, 0.10, 0.50]]
        for p in noktalar:
            r.nokta_git(np.array(p), 2.0)
            hata = 1000 * np.linalg.norm(r.tcp_p() - p)
            print("Hedef %s -> FK ile olculen TCP %s  | hata = %.2f mm"
                  % (p, np.round(r.tcp_p(), 4), hata))
        _pencere_acik_tut(r)


def demo_al():
    import mujoco.viewer
    rng = np.random.default_rng(1)
    model, data = sahne_yukle()
    pimi_yerlestir(model, data, rng)
    with mujoco.viewer.launch_passive(model, data) as v:
        r = Robot(model, data, viewer=v)
        r.bekle(0.5)
        kamera = Kamera(model, rng)
        pim_ust = kamera.olc(data.site_xpos[r.pim_ust_site])
        delik = kamera.olc(data.site_xpos[r.delik_site])
        print("Pim tahmini:", np.round(pim_ust, 4), " gercek:", np.round(data.site_xpos[r.pim_ust_site], 4))
        r.durum_ayarla("YAKLAS"); r.nokta_git(pim_ust + [0, 0, 0.10])
        r.durum_ayarla("AL"); r.dogrusal_git(pim_ust); r.tut()
        r.dogrusal_git(pim_ust + [0, 0, 0.12])
        r.durum_ayarla("TASI")
        r.nokta_git(np.array([delik[0], delik[1], delik[2] + DELIK_DERINLIK + 2 * PIM_YARI_BOY + 0.03]))
        print("Pim deligin ustunde. Pencereyi kapatarak cikabilirsin.")
        _pencere_acik_tut(r)


def demo_kamera():
    import matplotlib.pyplot as plt
    model, data = sahne_yukle()
    pimi_yerlestir(model, data, np.random.default_rng(1))
    renderer = mujoco.Renderer(model, 480, 640)
    renderer.update_scene(data, camera="ust_kamera")
    yol = os.path.join(SONUC_KLASOR, "kamera.png")
    plt.imsave(yol, renderer.render())
    print("Kaydedildi:", yol)


def demo_tak(strateji, hata_mm):
    import mujoco.viewer
    model, data = sahne_yukle()
    with mujoco.viewer.launch_passive(model, data) as v:
        try:
            sonuc, robot = kos(strateji, hata_mm, viewer=v, model_data=(model, data), tohum=3)
        except PencereKapandi:
            return
        print("\nSONUC:")
        for k, val in sonuc.items():
            print("  %-24s %s" % (k, val))
        cizim_tek_deneme(robot, "deneme_%s_%gmm.png" % (strateji, hata_mm))
        _pencere_acik_tut(robot)


def cizim_tek_deneme(robot, dosya):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    L = np.array(robot.log)
    t, durum, z, F = L[:, 0], L[:, 1], L[:, 4], L[:, 5:8]
    bas = np.argmax(durum >= DURUMLAR.index("TEMAS_ARA")) if np.any(
        durum >= DURUMLAR.index("TEMAS_ARA")) else 0
    bas = max(bas - 100, 0)
    fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
    ax[0].plot(t[bas:], F[bas:, 2], label="Fz (temas)")
    ax[0].plot(t[bas:], F[bas:, 0], label="Fx", alpha=0.7)
    ax[0].plot(t[bas:], F[bas:, 1], label="Fy", alpha=0.7)
    ax[0].set_ylabel("Kuvvet [N]"); ax[0].legend(); ax[0].grid(alpha=0.3)
    ax[1].plot(t[bas:], 1000 * (z[bas:] - z[bas:].min()))
    ax[1].set_ylabel("TCP z [mm]\n(en alta gore)"); ax[1].grid(alpha=0.3)
    ax[2].step(t[bas:], durum[bas:], where="post")
    ax[2].set_yticks(range(len(DURUMLAR))); ax[2].set_yticklabels(DURUMLAR, fontsize=7)
    ax[2].set_xlabel("Zaman [s]"); ax[2].grid(alpha=0.3)
    fig.suptitle(dosya.replace(".png", ""))
    yol = os.path.join(SONUC_KLASOR, dosya)
    fig.tight_layout(); fig.savefig(yol, dpi=130)
    print("Grafik kaydedildi:", yol)


if __name__ == "__main__":
    mod = sys.argv[1] if len(sys.argv) > 1 else "tak"
    if mod == "hareket":
        demo_hareket()
    elif mod == "al":
        demo_al()
    elif mod == "kamera":
        demo_kamera()
    elif mod == "tak":
        strateji = sys.argv[2] if len(sys.argv) > 2 else "impedans_arama"
        hata = float(sys.argv[3]) if len(sys.argv) > 3 else 2.0
        demo_tak(strateji, hata)
    else:
        print(__doc__)
