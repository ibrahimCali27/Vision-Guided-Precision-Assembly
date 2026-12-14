"""
ADIM 2 - Montaj sahnesi
------------------------
Hazir Franka Panda modelini (mujoco_menagerie) alir ve ustune bizim
montaj istasyonumuzu ekler:
  - masa
  - kare kesitli pim (peg)          -> robotun alacagi parca
  - kare delikli blok (hole)        -> montaj noktasi (tolerans = clearance)
  - robot bilegine basit bir tutucu + kuvvet/tork (F/T) sensoru
  - masaya tepeden bakan sabit kamera
  - pimi tutmak icin "weld" (yapistirma) baglantisi

Robotun motorlarini TORK kontrollu yapiyoruz (motor actuator). Boylece
hem pozisyon kontrolunu hem de impedans kontrolunu kendimiz yazabiliyoruz.

Calistirma (deponun ana klasorunden):  python simulation/sahne.py
"""
import os

KLASOR = os.path.dirname(os.path.abspath(__file__))
PANDA_KLASOR = os.path.join(KLASOR, "mujoco_menagerie", "franka_emika_panda")

# ---- Sahne parametreleri (deneylerde degistirecegiz) ----------------------
MASA_Z = 0.20            # masa ust yuzeyinin yuksekligi (m)
PIM_YARI = 0.010         # pim yari kenari  -> pim 20 mm x 20 mm
PIM_YARI_BOY = 0.030     # pim yari boyu    -> pim 60 mm
DELIK_DERINLIK = 0.030   # delik derinligi  (m)
DELIK_MERKEZ = (0.55, 0.15)   # delikli blogun masadaki yeri (x, y)
PIM_BASLANGIC = (0.45, -0.15) # pimin varsayilan yeri (x, y)
EV_KONUMU = [0, 0, 0, -1.57079, 0, 1.57079, -0.7853]  # robot "home" eklem acilari


def sahne_xml(bosluk=0.001, mu=0.5):
    """bosluk: delik ile pim arasindaki toplam bosluk (m). 0.001 = 1 mm
       mu    : pim ve delik yuzeyleri arasindaki surtunme katsayisi"""
    with open(os.path.join(PANDA_KLASOR, "panda_nohand.xml"), encoding="utf-8") as f:
        xml = f.read()

    # 1) Kucuk zaman adimi -> temas daha kararli
    xml = xml.replace('<option integrator="implicitfast" impratio="10"/>',
                      '<option integrator="implicitfast" impratio="10" timestep="0.001"/>')

    # 2) Bilege tutucu + F/T sensor sitesi + TCP (alet ucu) ekle
    tutucu = f"""<site name="attachment_site"/>
                      <body name="tutucu" pos="0 0 0">
                        <site name="ft_site" pos="0 0 0" size="0.005" rgba="0 0 1 1"/>
                        <geom name="tutucu_govde" type="box" size="0.02 0.02 0.02" pos="0 0 0.02"
                              rgba="0.2 0.2 0.2 1" contype="0" conaffinity="0" mass="0.2"/>
                        <site name="tcp" pos="0 0 0.04" size="0.004" rgba="1 1 0 1"/>
                      </body>"""
    xml = xml.replace('<site name="attachment_site"/>', tutucu, 1)

    # 3) Pozisyon aktuatorlerini kaldir, yerine tork motorlari koy
    bas = xml.index("<actuator>")
    son = xml.index("</actuator>") + len("</actuator>")
    limitler = [87, 87, 87, 87, 12, 12, 12]
    motorlar = "\n".join(
        f'    <motor name="m{i+1}" joint="joint{i+1}" ctrlrange="-{l} {l}"/>'
        for i, l in enumerate(limitler))
    xml = xml[:bas] + "<actuator>\n" + motorlar + "\n  </actuator>" + xml[son:]

    # 4) Keyframe'i kaldir (pim eklenince boyut degisiyor, ev konumunu Python'da veriyoruz)
    bas = xml.index("<keyframe>")
    son = xml.index("</keyframe>") + len("</keyframe>")
    xml = xml[:bas] + xml[son:]

    # 5) Delik duvarlari: kare delik = 4 kutu
    a = PIM_YARI + bosluk / 2      # delik yari kenari
    O = 0.045                      # blok dis yari kenari
    d = DELIK_DERINLIK / 2
    w = (O - a) / 2                # duvar yari kalinligi
    c = a + w                      # duvar merkezinin delik merkezine uzakligi
    dx, dy = DELIK_MERKEZ
    duvar = f'friction="{mu} 0.005 0.0001" rgba="0.3 0.5 0.8 1"'
    duvarlar = f"""
    <body name="delik_blok" pos="{dx} {dy} {MASA_Z}">
      <site name="delik_merkez" pos="0 0 0" size="0.003" rgba="0 1 0 1"/>
      <geom name="duvar_xp" type="box" size="{w} {O} {d}" pos="{c} 0 {d}" {duvar}/>
      <geom name="duvar_xn" type="box" size="{w} {O} {d}" pos="{-c} 0 {d}" {duvar}/>
      <geom name="duvar_yp" type="box" size="{a} {w} {d}" pos="0 {c} {d}" {duvar}/>
      <geom name="duvar_yn" type="box" size="{a} {w} {d}" pos="0 {-c} {d}" {duvar}/>
    </body>"""

    px, py = PIM_BASLANGIC
    dunya = f"""<worldbody>
    <light pos="0 0 2"/>
    <light pos="0.5 0 1.5" dir="0 0 -1" directional="true"/>
    <geom name="zemin" size="0 0 0.05" type="plane" material="zemin_mat"/>
    <geom name="masa" type="box" size="0.30 0.40 {MASA_Z/2}" pos="0.55 0 {MASA_Z/2}"
          rgba="0.8 0.7 0.55 1" friction="{mu} 0.005 0.0001"/>
    <camera name="ust_kamera" pos="0.5 0 1.3" xyaxes="0 -1 0 1 0 0" fovy="50"/>

"""
    xml = xml.replace("<worldbody>", dunya, 1)

    # Pim ve delikli blok worldbody'nin SONUNA eklenir. Boylece robotun 7 eklemi
    # qpos[0:7]'de kalir, pimin serbest eklemi qpos[7:14]'e gelir.
    nesneler = f"""
    <body name="pim" pos="{px} {py} {MASA_Z + PIM_YARI_BOY}">
      <freejoint name="pim_serbest"/>
      <!-- Kutle ve atalet bilerek yuksek tutuldu: MuJoCo'da weld baglantisinin
           rijitligi govde ataletiyle olceklenir; hafif pim elde "esner". -->
      <inertial pos="0 0 0" mass="0.3" diaginertia="0.002 0.002 0.002"/>
      <geom name="pim_geom" type="box" size="{PIM_YARI} {PIM_YARI} {PIM_YARI_BOY}"
            rgba="0.85 0.2 0.2 1" friction="{mu} 0.005 0.0001"/>
      <site name="pim_ust" pos="0 0 {PIM_YARI_BOY}" size="0.003" rgba="1 1 1 1"/>
    </body>{duvarlar}
  """
    xml = xml.replace("</worldbody>", nesneler + "</worldbody>", 1)

    # 6) Gorsel ayarlar, sensorler, tutma baglantisi
    ekler = f"""
  <visual>
    <headlight diffuse="0.6 0.6 0.6" ambient="0.3 0.3 0.3" specular="0 0 0"/>
    <global azimuth="150" elevation="-25"/>
  </visual>
  <asset>
    <texture type="skybox" builtin="gradient" rgb1="0.3 0.5 0.7" rgb2="0 0 0" width="512" height="3072"/>
    <texture type="2d" name="zemin_tex" builtin="checker" mark="edge" rgb1="0.2 0.3 0.4"
             rgb2="0.1 0.2 0.3" markrgb="0.8 0.8 0.8" width="300" height="300"/>
    <material name="zemin_mat" texture="zemin_tex" texuniform="true" texrepeat="5 5" reflectance="0.2"/>
  </asset>
  <sensor>
    <force  name="ft_kuvvet" site="ft_site"/>
    <torque name="ft_tork"   site="ft_site"/>
  </sensor>
  <equality>
    <weld name="tutma" body1="tutucu" body2="pim" active="false" solref="0.002 1" solimp="0.99 0.995 0.001"/>
  </equality>
</mujoco>"""
    xml = xml.replace("</mujoco>", ekler)
    return xml


def sahne_yukle(bosluk=0.001, mu=0.5):
    """XML'i panda klasorune yazar (mesh dosyalari orada) ve modeli yukler."""
    import mujoco
    # Her islem kendi dosyasini yazar: deneyler paralel calisirken birbirinin
    # yarim yazilmis dosyasini okumasinlar.
    yol = os.path.join(PANDA_KLASOR, "montaj_sahne_%d.xml" % os.getpid())
    with open(yol, "w", encoding="utf-8") as f:
        f.write(sahne_xml(bosluk, mu))
    model = mujoco.MjModel.from_xml_path(yol)
    try:
        os.remove(yol)
    except OSError:
        pass
    data = mujoco.MjData(model)
    data.qpos[:7] = EV_KONUMU
    mujoco.mj_forward(model, data)
    return model, data


if __name__ == "__main__":
    import time
    import numpy as np
    import mujoco
    import mujoco.viewer

    model, data = sahne_yukle()
    print("Model yuklendi:", model.nbody, "govde,", model.nu, "motor,", model.nq, "konum degiskeni")

    # Motorlar tork kontrollu oldugu icin robot kendi agirligiyla duser.
    # Bunu engellemek icin basit bir kontrolcu: yercekimi telafisi + eklem PD.
    hedef = np.array(EV_KONUMU)
    Kp, Kd = 200.0, 20.0
    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            t0 = time.time()
            q, dq = data.qpos[:7], data.qvel[:7]
            data.ctrl[:] = data.qfrc_bias[:7] + Kp * (hedef - q) - Kd * dq
            mujoco.mj_step(model, data)
            viewer.sync()
            kalan = model.opt.timestep - (time.time() - t0)
            if kalan > 0:
                time.sleep(kalan)
