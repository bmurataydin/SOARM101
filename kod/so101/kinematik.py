"""
so101/kinematik.py — SO-ARM101 (follower) kinematiği, doğrudan URDF'den.

NE YAPAR?
    * so101.urdf dosyasını okur (xml), base_link -> gripper_frame_link zincirini kurar.
    * İleri kinematik (FK): eklem açıları (radyan) -> uç efektör konumu ve yönelimi.
    * Geometrik Jacobian (6x5): [doğrusal hız; açısal hız] = J * eklem hızları.
    * Ters kinematik (IK): sayısal, sönümlü en küçük kareler (Damped Least Squares),
      eklem limitleri ile kırpma ve birkaç farklı başlangıçtan yeniden deneme.
    * LeRobot açıları (derece) <-> model açıları (radyan) dönüşümü.

NASIL ÇALIŞTIRILIR?
    kod/ klasöründeyken kendi kendini test eder:
        python -m so101.kinematik

URDF KAYNAĞI
    TheRobotStudio/SO-ARM100 deposu, Simulation/SO101/so101_new_calib.urdf
    https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf
    (onshape-to-robot ile üretilmiş; bu klasöre so101.urdf adıyla kopyalandı)

AÇI KONVANSİYONU (ÖNEMLİ)
    "new_calib" URDF'de her eklemin sıfırı, eklem aralığının ORTASINA konmuştur.
    LeRobot da use_degrees=True iken açıyı şöyle hesaplar (motors_bus.py, _normalize):
        derece = (ham_deger - orta) * 360 / 4095,   orta = (kalibrasyon_min + kalibrasyon_max) / 2
    Yani LeRobot'un 0 derecesi = kalibrasyonda kaydedilen hareket aralığının ortası.
    LeRobot'un kendi kinematik modülü (lerobot/model/kinematics.py) de bu URDF ile
    işaret çevirmeden, sadece np.deg2rad(...) kullanır. Bu yüzden varsayılan dönüşüm:
        q_model_rad = YON * radians(derece_lerobot - OFSET_DEG)      (YON=+1, OFSET=0)
    DOĞRULA: Kalibrasyonda kolu her eklemin tam ucuna kadar götürmezseniz "orta"
    birkaç derece kayabilir; bazı eklemlerin dönüş yönü de modelle ters çıkabilir.
    05_ileri_kinematik_canli.py ile kolu bilinen pozlara getirip YON / OFSET_DEG
    sözlüklerini aşağıda düzeltin.

    Tutucu (gripper): LeRobot'ta 0..100 (0 = kapalı, 100 = açık; DOĞRULA), URDF'de
    -10°..+100° arası döner eklem. Doğrusal eşleme yapıyoruz (yaklaşık).

    Kinematik zincire tutucu eklemi dahil DEĞİLDİR (uç noktası gripper_frame_link,
    yani parmak uçları arasındaki nokta). Kol 5 serbestlik derecelidir: tam 6B
    poz (konum + her yönelim) her zaman elde edilemez; IK varsayılan olarak sadece
    konumu (x, y, z) hedefler.

BİRİMLER: uzunluk metre, açı radyan (aksi yazmadıkça). Koordinat sistemi base_link:
    z yukarı, x kolun sıfır pozunda uzandığı yön (ileri), y sol (sağ el kuralı).

SIFIR POZU (tüm açılar 0): üst kol neredeyse dik yukarı, ön kol + bilek yatay ileri
    ("L" / "Γ" şekli). Uç (gripper_frame_link) ≈ (0.391, 0.000, 0.227) m.
MODELDE POZİTİF YÖNLER (self-test ile hesaplandı; gerçek kolda DOĞRULA):
    shoulder_pan  + : uç -y yönüne döner (yukarıdan bakınca saat yönü)
    shoulder_lift + : üst kol öne/aşağı yatar
    elbow_flex    + : ön kol aşağı bükülür
    wrist_flex    + : bilek aşağı bükülür
    wrist_roll      : uç noktasının konumunu değiştirmez, sadece yönelimini.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET

import numpy as np

# ---------------------------------------------------------------------------
# Sabitler
# ---------------------------------------------------------------------------
URDF_YOLU = os.path.join(os.path.dirname(os.path.abspath(__file__)), "so101.urdf")

# Kol eklemleri (LeRobot motor isimleriyle aynı, URDF eklem isimleriyle de aynı)
EKLEMLER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
TUTUCU = "gripper"
TUM_MOTORLAR = EKLEMLER + [TUTUCU]

UC_LINK = "gripper_frame_link"  # LeRobot'un RobotKinematics varsayılanı ile aynı
TABAN_LINK = "base_link"

# LeRobot derece -> model radyan dönüşüm parametreleri (DOĞRULA, gerekirse düzeltin)
YON = {e: 1.0 for e in EKLEMLER}          # +1 veya -1
OFSET_DEG = {e: 0.0 for e in EKLEMLER}    # LeRobot açısı, modelin 0'ına denk gelen değer

# LeRobot tutucu aralığı
TUTUCU_LEROBOT_MIN, TUTUCU_LEROBOT_MAX = 0.0, 100.0


# ---------------------------------------------------------------------------
# Küçük matris yardımcıları
# ---------------------------------------------------------------------------
def rpy_to_R(r: float, p: float, y: float) -> np.ndarray:
    """URDF rpy (sabit eksenler X, sonra Y, sonra Z) -> 3x3 dönme matrisi. R = Rz(y) Ry(p) Rx(r)."""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def eksen_aci_R(eksen: np.ndarray, aci: float) -> np.ndarray:
    """Rodrigues formülü: birim eksen etrafında 'aci' kadar dönme."""
    k = eksen / np.linalg.norm(eksen)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(aci) * K + (1 - math.cos(aci)) * (K @ K)


def homojen(R: np.ndarray, p) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def R_to_rpy(R: np.ndarray):
    """3x3 dönme matrisi -> (roll, pitch, yaw), URDF konvansiyonu (yazdırma amaçlı)."""
    pitch = math.atan2(-R[2, 0], math.hypot(R[0, 0], R[1, 0]))
    if abs(math.cos(pitch)) < 1e-9:  # gimbal kilidi
        return 0.0, pitch, math.atan2(-R[0, 1], R[1, 1])
    return math.atan2(R[2, 1], R[2, 2]), pitch, math.atan2(R[1, 0], R[0, 0])


# ---------------------------------------------------------------------------
# URDF okuma
# ---------------------------------------------------------------------------
class Eklem:
    """URDF'deki tek bir eklemin kinematik bilgisi."""

    def __init__(self, ad, tip, ebeveyn, cocuk, T_origin, eksen, alt, ust):
        self.ad = ad
        self.tip = tip              # "revolute" veya "fixed"
        self.ebeveyn = ebeveyn
        self.cocuk = cocuk
        self.T_origin = T_origin    # ebeveyn link -> eklem çerçevesi (q=0 iken)
        self.eksen = eksen          # eklem çerçevesinde dönme ekseni
        self.alt = alt              # alt limit [rad]
        self.ust = ust              # üst limit [rad]

    def __repr__(self):
        return f"Eklem({self.ad}, {self.tip}, {self.ebeveyn}->{self.cocuk})"


def urdf_oku(yol: str = URDF_YOLU) -> dict[str, Eklem]:
    """URDF içindeki tüm eklemleri {ad: Eklem} olarak döndürür."""
    kok = ET.parse(yol).getroot()
    eklemler = {}
    for j in kok.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz", "0 0 0").split())] if o is not None else [0, 0, 0]
        rpy = [float(v) for v in (o.get("rpy", "0 0 0").split())] if o is not None else [0, 0, 0]
        a = j.find("axis")
        eksen = np.array([float(v) for v in a.get("xyz").split()]) if a is not None else np.zeros(3)
        lim = j.find("limit")
        alt = float(lim.get("lower")) if lim is not None else 0.0
        ust = float(lim.get("upper")) if lim is not None else 0.0
        eklemler[j.get("name")] = Eklem(
            j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
            homojen(rpy_to_R(*rpy), xyz), eksen, alt, ust)
    return eklemler


# ---------------------------------------------------------------------------
# Kinematik model
# ---------------------------------------------------------------------------
class SO101Kinematik:
    """
    base_link -> gripper_frame_link seri zinciri.

    Örnek:
        kin = SO101Kinematik()
        T = kin.fk(np.zeros(5))       # 4x4 homojen matris
        print(T[:3, 3])               # uç konumu [m]
    """

    def __init__(self, urdf_yolu: str = URDF_YOLU, uc_link: str = UC_LINK):
        tum = urdf_oku(urdf_yolu)
        cocuktan = {e.cocuk: e for e in tum.values()}
        # Uçtan tabana doğru zinciri geri yürü
        zincir = []
        link = uc_link
        while link != TABAN_LINK:
            if link not in cocuktan:
                raise ValueError(f"URDF'de '{link}' linkine giden eklem bulunamadı")
            e = cocuktan[link]
            zincir.append(e)
            link = e.ebeveyn
        self.zincir = list(reversed(zincir))
        self.hareketli = [e for e in self.zincir if e.tip in ("revolute", "continuous")]
        adlar = [e.ad for e in self.hareketli]
        if adlar != EKLEMLER:
            raise ValueError(f"Beklenen eklem sırası {EKLEMLER}, URDF'de bulunan {adlar}")
        self.alt = np.array([e.alt for e in self.hareketli])
        self.ust = np.array([e.ust for e in self.hareketli])
        self.n = len(self.hareketli)
        tutucu = tum.get(TUTUCU)
        self.tutucu_alt, self.tutucu_ust = (tutucu.alt, tutucu.ust) if tutucu else (-0.1745, 1.745)

    # ---------------- İleri kinematik ----------------
    def fk_tum(self, q):
        """
        Tüm ara çerçeveleri hesaplar.
        Döndürür: (eklem_cerceveleri, T_uc)
            eklem_cerceveleri: her hareketli eklem için, eklem döndürülmeden ÖNCEKİ
                               dünya çerçevesi (konumu = eklem merkezi, z'si eksen değil!)
            T_uc: uç efektörün 4x4 dünya dönüşümü
        """
        q = np.asarray(q, dtype=float)
        T = np.eye(4)
        cerceveler = []
        i = 0
        for e in self.zincir:
            T = T @ e.T_origin
            if e.tip in ("revolute", "continuous"):
                cerceveler.append((T.copy(), e))
                T = T @ homojen(eksen_aci_R(e.eksen, q[i]), [0, 0, 0])
                i += 1
        return cerceveler, T

    def fk(self, q) -> np.ndarray:
        """Eklem açıları (5, radyan) -> uç efektör 4x4 dönüşümü (base_link çerçevesinde)."""
        return self.fk_tum(q)[1]

    def konum(self, q) -> np.ndarray:
        """Sadece uç efektör konumu [x, y, z] (metre)."""
        return self.fk(q)[:3, 3]

    def cubuk_noktalari(self, q) -> np.ndarray:
        """Çizim için: taban, her eklem merkezi ve uç noktası (N x 3)."""
        cerceveler, T_uc = self.fk_tum(q)
        noktalar = [np.zeros(3)] + [T[:3, 3] for T, _ in cerceveler] + [T_uc[:3, 3]]
        return np.array(noktalar)

    # ---------------- Jacobian ----------------
    def jacobian(self, q) -> np.ndarray:
        """
        Geometrik Jacobian, 6 x 5, base_link çerçevesinde.
            ilk 3 satır: uç noktanın doğrusal hızı   Jv_i = z_i x (p_uc - p_i)
            son 3 satır: uç çerçevenin açısal hızı   Jw_i = z_i
        z_i = eklem ekseninin dünya çerçevesindeki yönü, p_i = eklem merkezi.
        """
        cerceveler, T_uc = self.fk_tum(q)
        p_uc = T_uc[:3, 3]
        J = np.zeros((6, self.n))
        for i, (T, e) in enumerate(cerceveler):
            z = T[:3, :3] @ (e.eksen / np.linalg.norm(e.eksen))
            p = T[:3, 3]
            J[:3, i] = np.cross(z, p_uc - p)
            J[3:, i] = z
        return J

    # ---------------- Ters kinematik ----------------
    def ik(self, hedef_konum, q0=None, hedef_R=None, yonelim_agirlik=0.3,
           sabit_eklemler=("wrist_roll",), lam=0.01, maks_iter=300, tol=1e-4,
           maks_adim=0.2, deneme=8, rastgele_tohum=0):
        """
        Sayısal ters kinematik (Damped Least Squares / Levenberg-Marquardt benzeri).

            dq = J^T (J J^T + lam^2 I)^-1 * hata

        Parametreler:
            hedef_konum     : [x, y, z] metre (base_link çerçevesi)
            q0              : başlangıç tahmini (radyan, 5). Genelde kolun şu anki açısı.
            hedef_R         : (isteğe bağlı) 3x3 hedef yönelim. Kol 5 DOF olduğu için
                              tam sağlanamayabilir; yonelim_agirlik ile ağırlıklandırılır.
            sabit_eklemler  : IK'nın değiştirmeyeceği eklemler (varsayılan: bilek dönüşü).
            lam             : sönüm katsayısı (tekillik yakınında kararlılık sağlar)
            maks_adim       : bir iterasyonda bir eklemin en fazla değişimi [rad]
            deneme          : başarısız olursa rastgele başlangıçlarla yeniden deneme sayısı
        Döndürür: (q_cozum, basarili_mi, konum_hatasi_m)
        Eklem limitleri her adımda uygulanır (np.clip).
        """
        hedef_konum = np.asarray(hedef_konum, dtype=float)
        q0 = np.zeros(self.n) if q0 is None else np.clip(np.asarray(q0, float), self.alt, self.ust)
        maske = np.array([e.ad not in sabit_eklemler for e in self.hareketli], dtype=float)
        rng = np.random.default_rng(rastgele_tohum)

        en_iyi_q, en_iyi_hata = q0.copy(), np.inf
        for k in range(deneme):
            if k == 0:
                q = q0.copy()
            else:  # rastgele başlangıç (sabit eklemler q0'da kalır)
                q = np.where(maske > 0, rng.uniform(self.alt * 0.8, self.ust * 0.8), q0)
            for _ in range(maks_iter):
                T = self.fk(q)
                e_p = hedef_konum - T[:3, 3]
                J = self.jacobian(q)
                if hedef_R is not None and yonelim_agirlik > 0:
                    # Yönelim hatası: R_hata = R_hedef * R^T -> eksen-açı vektörü (küçük açı yaklaşımı)
                    R_h = hedef_R @ T[:3, :3].T
                    e_w = 0.5 * np.array([R_h[2, 1] - R_h[1, 2], R_h[0, 2] - R_h[2, 0], R_h[1, 0] - R_h[0, 1]])
                    hata = np.concatenate([e_p, yonelim_agirlik * e_w])
                    Jk = np.vstack([J[:3], yonelim_agirlik * J[3:]])
                else:
                    hata = e_p
                    Jk = J[:3]
                if np.linalg.norm(e_p) < tol and (hedef_R is None or np.linalg.norm(hata[3:]) < 1e-2):
                    break
                Jk = Jk * maske  # sabit eklemlerin sütunlarını sıfırla
                A = Jk @ Jk.T + (lam ** 2) * np.eye(Jk.shape[0])
                dq = Jk.T @ np.linalg.solve(A, hata)
                dq = np.clip(dq, -maks_adim, maks_adim)
                q = np.clip(q + dq, self.alt, self.ust)
            hata_m = float(np.linalg.norm(hedef_konum - self.konum(q)))
            if hata_m < en_iyi_hata:
                en_iyi_q, en_iyi_hata = q.copy(), hata_m
            if hata_m < max(tol * 5, 1e-3):  # 1 mm altı yeterli
                break
        return en_iyi_q, en_iyi_hata < 1e-3, en_iyi_hata


# ---------------------------------------------------------------------------
# LeRobot <-> model dönüşümleri
# ---------------------------------------------------------------------------
def lerobot_to_model(lerobot_deg) -> np.ndarray:
    """
    LeRobot açıları -> model açıları (radyan, 5 eleman, EKLEMLER sırasıyla).
    Girdi: {"shoulder_pan.pos": 12.3, ...} sözlüğü (get_observation çıktısı)
           veya {"shoulder_pan": 12.3, ...} ya da 5 elemanlı dizi (derece).
    """
    if isinstance(lerobot_deg, dict):
        deg = [float(lerobot_deg.get(f"{e}.pos", lerobot_deg.get(e))) for e in EKLEMLER]
    else:
        deg = list(lerobot_deg)[:5]
    return np.array([YON[e] * math.radians(d - OFSET_DEG[e]) for e, d in zip(EKLEMLER, deg)])


def model_to_lerobot(q_rad) -> dict[str, float]:
    """Model açıları (radyan, 5) -> {"shoulder_pan.pos": derece, ...} (send_action formatı)."""
    return {f"{e}.pos": YON[e] * math.degrees(q) + OFSET_DEG[e] for e, q in zip(EKLEMLER, q_rad)}


def tutucu_lerobot_to_rad(deger: float, alt: float = -0.174533, ust: float = 1.74533) -> float:
    """LeRobot tutucu (0..100) -> URDF tutucu eklem açısı (rad). Doğrusal yaklaşım, DOĞRULA."""
    oran = (deger - TUTUCU_LEROBOT_MIN) / (TUTUCU_LEROBOT_MAX - TUTUCU_LEROBOT_MIN)
    return alt + oran * (ust - alt)


def tutucu_rad_to_lerobot(aci: float, alt: float = -0.174533, ust: float = 1.74533) -> float:
    oran = (aci - alt) / (ust - alt)
    return TUTUCU_LEROBOT_MIN + oran * (TUTUCU_LEROBOT_MAX - TUTUCU_LEROBOT_MIN)


def dogrusal_yol(p_bas, p_son, adim_m=0.005):
    """İki nokta arasında düz çizgi üzerinde ara noktalar (en fazla adim_m aralıklı)."""
    p_bas, p_son = np.asarray(p_bas, float), np.asarray(p_son, float)
    n = max(2, int(math.ceil(np.linalg.norm(p_son - p_bas) / adim_m)) + 1)
    return [p_bas + (p_son - p_bas) * t for t in np.linspace(0.0, 1.0, n)]


# ---------------------------------------------------------------------------
# Kendi kendini test
# ---------------------------------------------------------------------------
def _self_test():
    np.set_printoptions(precision=4, suppress=True)
    kin = SO101Kinematik()
    print("URDF:", URDF_YOLU)
    print("Zincir:", " -> ".join(f"{e.ad}({e.tip})" for e in kin.zincir))
    print("\nEklem limitleri (derece):")
    for e in kin.hareketli:
        print(f"  {e.ad:14s} {math.degrees(e.alt):8.2f} .. {math.degrees(e.ust):8.2f}")

    # 1) Sıfır pozu
    T0 = kin.fk(np.zeros(5))
    print("\n[1] Sıfır pozu (tüm LeRobot açıları = 0):")
    print("    uç konumu [m] :", T0[:3, 3])
    print("    uç rpy [derece]:", np.degrees(R_to_rpy(T0[:3, :3])))
    print("    çubuk noktaları (taban, eklemler, uç):")
    for ad, p in zip(["taban"] + EKLEMLER + ["uç"], kin.cubuk_noktalari(np.zeros(5))):
        print(f"      {ad:14s} {p}")

    # 2) Jacobian'ı sonlu farklarla karşılaştır
    rng = np.random.default_rng(1)
    maks_fark = 0.0
    for _ in range(20):
        q = rng.uniform(kin.alt, kin.ust)
        J = kin.jacobian(q)
        Jn = np.zeros((3, 5))
        h = 1e-6
        for i in range(5):
            dq = np.zeros(5); dq[i] = h
            Jn[:, i] = (kin.konum(q + dq) - kin.konum(q - dq)) / (2 * h)
        maks_fark = max(maks_fark, np.abs(J[:3] - Jn).max())
        # açısal kısım: R(q+h) R(q)^T ~ I + [w]x h
        Jw = np.zeros((3, 5))
        for i in range(5):
            dq = np.zeros(5); dq[i] = h
            dR = kin.fk(q + dq)[:3, :3] @ kin.fk(q - dq)[:3, :3].T
            Jw[:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (4 * h)
        maks_fark = max(maks_fark, np.abs(J[3:] - Jw).max())
    print(f"\n[2] Jacobian vs sonlu fark, en büyük fark: {maks_fark:.2e}",
          "TAMAM" if maks_fark < 1e-5 else "HATA!")
    assert maks_fark < 1e-5

    # 3) IK gidiş-dönüş: rastgele erişilebilir hedefler
    basari, hatalar = 0, []
    N = 50
    for k in range(N):
        q_gercek = rng.uniform(kin.alt * 0.9, kin.ust * 0.9)
        q_gercek[4] = 0.0  # wrist_roll konumu etkilemez (uç ekseni üzerinde), sabit tutuyoruz
        hedef = kin.konum(q_gercek)
        q_bas = np.clip(q_gercek + rng.normal(0, 0.4, 5), kin.alt, kin.ust)
        q_bas[4] = 0.0
        q_coz, ok, hata = kin.ik(hedef, q_bas, rastgele_tohum=k)
        basari += ok
        hatalar.append(hata)
        assert np.all(q_coz >= kin.alt - 1e-9) and np.all(q_coz <= kin.ust + 1e-9)
    print(f"\n[3] IK: {basari}/{N} başarılı, ortanca hata {np.median(hatalar)*1000:.3f} mm,"
          f" en kötü {max(hatalar)*1000:.3f} mm")
    assert basari >= 0.9 * N

    # 4) Erişilemez hedef: makul davranmalı (patlamamalı)
    q_coz, ok, hata = kin.ik([1.0, 0.0, 0.2], np.zeros(5))
    print(f"[4] Erişilemez hedef (1 m uzakta): başarılı={ok}, kalan hata={hata:.3f} m (beklenen: başarısız)")
    assert not ok

    # 5) Yönelim hedefli IK: aşağı bakan tutucu (yaklaşık; 5 DOF)
    q_ref = np.radians([20, -30, 40, 60, 0])
    T_ref = kin.fk(q_ref)
    q_coz, ok, hata = kin.ik(T_ref[:3, 3], np.zeros(5), hedef_R=T_ref[:3, :3], yonelim_agirlik=0.5)
    R_hata = T_ref[:3, :3].T @ kin.fk(q_coz)[:3, :3]
    aci_hata = math.degrees(math.acos(max(-1, min(1, (np.trace(R_hata) - 1) / 2))))
    print(f"[5] Konum+yönelim IK: konum hatası {hata*1000:.3f} mm, yönelim hatası {aci_hata:.2f}°")

    # 6) LeRobot <-> model dönüşümü gidiş-dönüş
    gozlem = {"shoulder_pan.pos": 10.0, "shoulder_lift.pos": -45.0, "elbow_flex.pos": 30.0,
              "wrist_flex.pos": 70.0, "wrist_roll.pos": -5.0, "gripper.pos": 50.0}
    q = lerobot_to_model(gozlem)
    geri = model_to_lerobot(q)
    fark = max(abs(geri[k] - gozlem[k]) for k in geri)
    print(f"[6] LeRobot->model->LeRobot dönüşüm farkı: {fark:.2e} derece")
    assert fark < 1e-9
    g = tutucu_lerobot_to_rad(50.0)
    assert abs(tutucu_rad_to_lerobot(g) - 50.0) < 1e-9

    # 7) Düz çizgi yolu
    yol = dogrusal_yol([0.2, 0, 0.1], [0.2, 0.1, 0.1], 0.01)
    print(f"[7] 10 cm düz çizgi, 1 cm adımla {len(yol)} ara nokta")
    print("\nTüm testler GEÇTİ.")


if __name__ == "__main__":
    _self_test()
