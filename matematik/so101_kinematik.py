# -*- coding: utf-8 -*-
"""
so101_kinematik.py — SO-ARM101 (SO-101 follower) için referans kinematik + dinamik kütüphanesi
================================================================================================

Bu dosya, KINEMATIK_VE_DINAMIK.md belgesindeki denklemlerin birebir sayısal karşılığıdır.
Sadece numpy kullanır (xml.etree standart kütüphanedir).

BİRİMLER (her fonksiyonda geçerlidir):
    * Açılar      : RADYAN
    * Uzunluklar  : METRE
    * Kütle       : kg,  Atalet: kg·m²,  Tork: N·m,  Yerçekimi: 9.80665 m/s²

İKİ AÇI KAVRAMI — KARIŞTIRMAYIN:
    q      : "URDF eklem açısı" = so101_new_calib.urdf içindeki eklem değişkeni.
             q = 0, LeRobot "yeni kalibrasyon"unun sıfırıdır (her eklemin hareket aralığının ORTASI).
             LeRobot (use_degrees=True) derece değeri verir:  q = deg2rad(lerobot_derece).
    theta  : "DH açısı" = Denavit–Hartenberg tablosundaki θ_i.
             theta_i = s_i * q_i + theta_off_i      (s_i = ±1 yön işareti, theta_off_i sabit ofset)

ÇERÇEVELER:
    Tüm kartezyen sonuçlar URDF'nin "base_link" çerçevesinde verilir (z yukarı, x robotun önü).
    Uç işlevci (TCP) = URDF'deki "gripper_frame_link" (LeRobot RobotKinematics'in varsayılan hedef
    çerçevesi). TCP'nin z ekseni bilek-roll ekseni boyunca DIŞARI (kavrama yönü) bakar.

Kaynak: TheRobotStudio/SO-ARM100, Simulation/SO101/so101_new_calib.urdf
        (dosya commit 385e8d7c68e24945df6c60d9bd68837a4b7411ae, 2025-07-02) — kopyası: kaynaklar/

Çalıştırma:  python matematik\\so101_kinematik.py      -> self-test + örnek çıktılar
"""

from __future__ import annotations

import os
import xml.etree.ElementTree as ET

import numpy as np

# ----------------------------------------------------------------------------------------------
# 0) Genel sabitler
# ----------------------------------------------------------------------------------------------
G0 = 9.80665                      # standart yerçekimi ivmesi [m/s²]
KGCM_TO_NM = G0 / 100.0           # 1 kg·cm = 0.0980665 N·m

JOINT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]

# STS3215 tork değerleri (Waveshare ürün sayfası + Seeed wiki, bkz. md §9). 19.5 / 30 kg·cm = "locked-rotor" (stall).
# rated_kgcm (10 kg·cm) yalnızca ikincil satıcı listelerinde geçer -> VARSAYIM-7 (sürekli çalışma sınırı).
STS3215 = {
    "C001_7.4V": {"stall_kgcm": 19.5, "gear": "1:345", "not": "Standart follower / leader L2"},
    "C018_12V":  {"stall_kgcm": 30.0, "rated_kgcm": 10.0, "gear": "1:345",
                  "not": "Pro kit follower (12V). Waveshare: 30 kg·cm stall @12V, 2.7 A stall; nominal 10 kg·cm VARSAYIM"},
}

# MuJoCo modelindeki (Simulation/SO101/joints_properties.xml, Open Duck Mini'den uyarlanmış) STS3215 parametreleri:
# yansıyan rotor ataleti (armature) 0.028 kg·m², viskoz sönüm 0.60 N·m·s/rad, kuru sürtünme 0.052 N·m,
# kuvvet sınırı ±3.35 N·m.  URDF'de YOKTUR; dinamik fonksiyonlarda 'armature' parametresiyle eklenebilir.
STS3215_ARMATURE = 0.028
STS3215_DAMPING = 0.60
STS3215_FRICTIONLOSS = 0.052

# ----------------------------------------------------------------------------------------------
# 1) URDF verisi (so101_new_calib.urdf'den BİREBİR kopyalandı)
# ----------------------------------------------------------------------------------------------
# Her eklem: (ad, xyz, rpy, eksen, alt_limit, üst_limit)  — parent->child sırasıyla
URDF_JOINTS = [
    ("shoulder_pan",  (0.0388353, -8.97657e-09, 0.0624),       (3.14159, 4.18253e-17, -3.14159),       (0, 0, 1), -1.91986, 1.91986),
    ("shoulder_lift", (-0.0303992, -0.0182778, -0.0542),       (-1.5708, -1.5708, 0.0),                (0, 0, 1), -1.74533, 1.74533),
    ("elbow_flex",    (-0.11257, -0.028, 1.73763e-16),         (-3.63608e-16, 8.74301e-16, 1.5708),    (0, 0, 1), -1.69,    1.69),
    ("wrist_flex",    (-0.1349, 0.0052, 3.62355e-17),          (4.02456e-15, 8.67362e-16, -1.5708),    (0, 0, 1), -1.65806, 1.65806),
    ("wrist_roll",    (5.55112e-17, -0.0611, 0.0181),          (1.5708, 0.0486795, 3.14159),           (0, 0, 1), -2.74385, 2.84121),
]
# Sabit (fixed) TCP eklemi: gripper_link -> gripper_frame_link
URDF_TCP = ((-0.0079, -0.000218121, -0.0981274), (0.0, 3.14159, 0.0))
# Gripper (çene) eklemi: gripper_link -> moving_jaw_so101_v1_link (kinematik zincirde değil, sadece kütle)
URDF_GRIPPER = ((0.0202, 0.0188, -0.0234), (1.5708, -5.24284e-08, -1.41553e-15), -0.174533, 1.74533)

# Link atalet verileri: (kütle [kg], COM xyz [m] (link çerçevesinde), (ixx, ixy, ixz, iyy, iyz, izz) [kg·m²])
URDF_INERTIA = {
    "base_link":      (0.147,    (0.0137179, -5.19711e-05, 0.0334843),
                       (0.000114686, -4.59787e-07, 4.97151e-06, 0.000136117, 9.75275e-08, 0.000130364)),
    "shoulder_link":  (0.100006, (-0.0307604, -1.66727e-05, -0.0252713),
                       (8.3759e-05, 7.55525e-08, -1.16342e-06, 8.10403e-05, 1.54663e-07, 2.39783e-05)),
    "upper_arm_link": (0.103,    (-0.0898471, -0.00838224, 0.0184089),
                       (4.08002e-05, -1.97819e-05, -4.03016e-08, 0.000147318, 8.97326e-09, 0.000142487)),
    "lower_arm_link": (0.104,    (-0.0980701, 0.00324376, 0.0182831),
                       (2.87438e-05, 7.41152e-06, 1.26409e-06, 0.000159844, -4.90188e-08, 0.00014529)),
    "wrist_link":     (0.079,    (-0.000103312, -0.0386143, 0.0281156),
                       (3.68263e-05, 1.7893e-08, -5.28128e-08, 2.5391e-05, 3.6412e-06, 2.1e-05)),
    "gripper_link":   (0.087,    (0.000213627, 0.000245138, -0.025187),
                       (2.75087e-05, -3.35241e-07, -5.7352e-06, 4.33657e-05, -5.17847e-08, 3.45059e-05)),
    "moving_jaw":     (0.012,    (-0.00157495, -0.0300244, 0.0192755),
                       (6.61427e-06, -3.19807e-07, -5.90717e-09, 1.89032e-06, -1.09945e-07, 5.28738e-06)),
}
# Eklem i'nin hareket ettirdiği (child) link adı
CHILD_LINK = ["shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link"]

Q_LOWER = np.array([j[4] for j in URDF_JOINTS])
Q_UPPER = np.array([j[5] for j in URDF_JOINTS])

# ----------------------------------------------------------------------------------------------
# 2) Temel dönüşüm yardımcıları
# ----------------------------------------------------------------------------------------------
def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_R(r, p, y):
    """URDF konvansiyonu: R = Rz(yaw) · Ry(pitch) · Rx(roll)  (sabit eksenler etrafında X, sonra Y, sonra Z)."""
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def homog(R=np.eye(3), p=(0.0, 0.0, 0.0)):
    """3x3 dönüşüm + 3x1 öteleme -> 4x4 homojen matris."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T


def snap_angle(v, tol=1e-4):
    """VARSAYIM-1: URDF'deki 1.5708 / 3.14159 gibi değerler CAD dışa aktarımında YUVARLANMIŞ π/2, π'dir.
    π/2'nin katına tol'den yakın açıları tam kata 'yapıştırır'. (0.0486795 gibi gerçek açılar korunur.)"""
    k = np.round(v / (np.pi / 2))
    return k * np.pi / 2 if abs(v - k * np.pi / 2) < tol else v


def _origin(xyz, rpy, ideal=True):
    rpy = [snap_angle(a) for a in rpy] if ideal else list(rpy)
    return homog(rpy_to_R(*rpy), xyz)


# ----------------------------------------------------------------------------------------------
# 3) URDF zinciri ile doğrudan FK (DH'den BAĞIMSIZ referans)
# ----------------------------------------------------------------------------------------------
def urdf_fk_all(q, ideal=True, q_gripper=0.0):
    """URDF zincirini doğrudan çarpar:  T = Π_i [ T_origin,i · Rot(axis_i, q_i) ].

    q        : (5,) URDF eklem açıları [rad]
    ideal    : True -> VARSAYIM-1 (yuvarlanmış π/2 değerleri tam alınır); False -> dosyadaki ham sayılar
    döndürür : dict{link_adı: 4x4 base_link çerçevesinde poz [m]}; 'tcp' = gripper_frame_link
    """
    q = np.asarray(q, dtype=float)
    T = np.eye(4)
    out = {"base_link": T.copy()}
    for i, (name, xyz, rpy, axis, lo, hi) in enumerate(URDF_JOINTS):
        T = T @ _origin(xyz, rpy, ideal)
        # tüm eksenler (0,0,1) -> eklem dönüşü yerel z etrafında
        T = T @ homog(rot_z(q[i]))
        out[CHILD_LINK[i]] = T.copy()
    out["tcp"] = T @ _origin(*URDF_TCP, ideal)
    out["moving_jaw"] = T @ _origin(URDF_GRIPPER[0], URDF_GRIPPER[1], ideal) @ homog(rot_z(q_gripper))
    return out


def urdf_fk(q, ideal=True):
    """URDF zincirinden TCP pozu (4x4, base_link, metre)."""
    return urdf_fk_all(q, ideal)["tcp"]


# ----------------------------------------------------------------------------------------------
# 4) Standart DH tablosu  (URDF geometrisinden türetildi — md §4)
# ----------------------------------------------------------------------------------------------
#   A_i = Rz(θ_i) · Tz(d_i) · Tx(a_i) · Rx(α_i)       θ_i = s_i q_i + θoff_i
#   Kapalı formlar doğrudan URDF sayılarından:
_PHI2 = np.arctan2(0.11257, 0.028)          # üst kol: omuz-lift ekseni -> dirsek ekseni doğrusunun açısı
_PHI3 = np.arctan2(0.0052, 0.1349)          # ön kol: dirsek -> bilek ekseni doğrusunun açısı
_BETA = 0.0486795                           # URDF wrist_roll rpy'sindeki gerçek (yuvarlanmamış) açı

DH = {
    #          d [m]                    a [m]                     α [rad]      θoff [rad]               s
    "d":     np.array([0.0624 + 0.0542, 0.0,                      0.0,                    0.0182778 - 0.0181, 0.0611 + 0.0981274]),
    "a":     np.array([0.0303992,       np.hypot(0.11257, 0.028), np.hypot(0.1349, 0.0052), 0.0,              0.0]),
    "alpha": np.array([np.pi / 2,       0.0,                      0.0,                    np.pi / 2,          0.0]),
    "theta_off": np.array([0.0,         _PHI2,                    _PHI3 - _PHI2,          np.pi / 2 - _PHI3,  0.0]),
    "s":     np.array([-1.0,            -1.0,                     -1.0,                   -1.0,               -1.0]),
}

# base_link -> DH çerçeve 0 (omuz-pan ekseni üzerinde, z=0 tabanda, z0 yukarı)
T_BASE = homog(np.eye(3), (0.0388353, -8.97657e-09, 0.0))
# DH çerçeve 5 -> TCP (gripper_frame_link)
T_TOOL = (homog(np.eye(3), (0, 0, -0.0981274)) @ homog(rot_x(np.pi) @ rot_z(-_BETA))
          @ homog(rpy_to_R(0.0, np.pi, 0.0), URDF_TCP[0]))


def q_to_theta(q):
    """URDF/LeRobot açısı q [rad] -> DH açısı θ [rad]."""
    return DH["s"] * np.asarray(q, float) + DH["theta_off"]


def theta_to_q(theta):
    """DH açısı θ [rad] -> URDF açısı q [rad], [-π, π) aralığına sarılır."""
    q = (np.asarray(theta, float) - DH["theta_off"]) / DH["s"]
    return (q + np.pi) % (2 * np.pi) - np.pi


def dh_A(theta, d, a, alpha):
    """Tek bir standart DH dönüşümü A = Rz(θ) Tz(d) Tx(a) Rx(α) (kapalı form, md denk. (4.1))."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca,  st * sa, a * ct],
                     [st,  ct * ca, -ct * sa, a * st],
                     [0.0,      sa,       ca,      d],
                     [0.0,     0.0,      0.0,    1.0]])


def fk_frames(q):
    """DH çerçeveleri 0..5 ve TCP (hepsi base_link'te, 4x4).  q: URDF açıları [rad]."""
    th = q_to_theta(q)
    T = T_BASE.copy()
    frames = [T.copy()]
    for i in range(5):
        T = T @ dh_A(th[i], DH["d"][i], DH["a"][i], DH["alpha"][i])
        frames.append(T.copy())
    frames.append(T @ T_TOOL)
    return frames


def fk(q):
    """İleri kinematik: q [rad] (5,) -> TCP pozu 4x4 (base_link, metre)."""
    return fk_frames(q)[-1]


# Modified (Craig) DH: T_{i-1,i} = Rx(α_{i-1}) Tx(a_{i-1}) Rz(θ_i) Tz(d_i).
# Standart çarpım yeniden gruplanınca: MDH satırı i = (α_{i-1}, a_{i-1}, θ_i, d_i)  (standart tablodan kaydırma).
MDH = {
    "alpha_prev": np.concatenate([[0.0], DH["alpha"][:4]]),
    "a_prev":     np.concatenate([[0.0], DH["a"][:4]]),
    "d":          DH["d"].copy(),
    "theta_off":  DH["theta_off"].copy(),
    "s":          DH["s"].copy(),
}


def fk_mdh(q):
    """Modified DH ile FK (karşılaştırma amaçlı). Son satırdaki Tx(a5)Rx(α5) = I olduğundan T_TOOL aynıdır."""
    th = q_to_theta(q)
    T = T_BASE.copy()
    for i in range(5):
        T = T @ homog(rot_x(MDH["alpha_prev"][i]), (MDH["a_prev"][i], 0, 0)) \
              @ homog(rot_z(th[i]), (0, 0, MDH["d"][i]))
    return T @ T_TOOL


# ----------------------------------------------------------------------------------------------
# 5) Geometrik Jacobian
# ----------------------------------------------------------------------------------------------
def jacobian(q, point=None):
    """Geometrik Jacobian J (6x5), base_link'te, q'ya göre (dθ_i = s_i dq_i olduğundan s_i çarpanı var).

    ẋ = [v; ω] = J(q) q̇ ,  v: TCP (veya 'point') doğrusal hızı [m/s], ω: açısal hız [rad/s]
    J_i = s_i [ z_{i-1} × (p - o_{i-1}) ;  z_{i-1} ]
    """
    F = fk_frames(q)
    p = F[-1][:3, 3] if point is None else np.asarray(point, float)
    J = np.zeros((6, 5))
    for i in range(5):
        z, o = F[i][:3, 2], F[i][:3, 3]
        J[:3, i] = DH["s"][i] * np.cross(z, p - o)
        J[3:, i] = DH["s"][i] * z
    return J


# ----------------------------------------------------------------------------------------------
# 6) Ters kinematik
# ----------------------------------------------------------------------------------------------
def tool_pitch(q):
    """Yaklaşma (TCP z / bilek-roll) ekseninin KOL DÜZLEMİ içindeki pitch açısı γ [rad], (-π, π].

    Tanım: γ = θ2 + θ3 + θ4 − π/2  (md denk. 6.4). Kol düzlemi z1 eksenine diktir; γ, DH x1 ekseninden
    (kolun 'dışarı' yatay yönü) yukarı doğru ölçülür:  0 = ileri yatay, −π/2 = dik aşağı, +π/2 = dik yukarı.
    5 DOF kolda yaklaşma ekseni DAİMA bu düzlemdedir; bu yüzden yönelimden bağımsız seçilebilen tek açı γ'dır.
    """
    th = q_to_theta(q)
    g = th[1] + th[2] + th[3] - np.pi / 2
    return (g + np.pi) % (2 * np.pi) - np.pi


def ik_analytic(p, pitch, roll=0.0, check_limits=True):
    """Analitik (geometrik) IK — 5 DOF görev: TCP konumu (3) + yaklaşma pitch'i γ (1) + bilek roll'u (1).

    p      : hedef TCP konumu, base_link [m]
    pitch  : yaklaşma ekseninin yataydan açısı γ [rad] (0 = ileri yatay, -π/2 = dik aşağı)
    roll   : wrist_roll URDF açısı q5 [rad] (doğrudan verilir)
    döner  : [(q (5,), etiket, limit_içinde_mi), ...]  (en çok 4 çözüm: ön/arka × dirsek yukarı/aşağı)

    Yöntem (md §6.2): θ5 bilindiği için bilek+alet ofseti w(θ5) sabittir; z1 boyunca bileşeni yanal
    ofset, kalanı düzlemsel 3R zincirinin 'uç ofseti'dir. Sonra taban dönüşü θ1 + düzlemsel 2R.
    """
    assert abs(DH["alpha"][3] - np.pi / 2) < 1e-12 and DH["d"][1] == DH["d"][2] == 0.0
    d1, a1, a2, a3 = DH["d"][0], DH["a"][0], DH["a"][1], DH["a"][2]
    th5 = DH["s"][4] * roll + DH["theta_off"][4]
    # W = Tz(d4) Rx(α4) A5(θ5) T_TOOL  -> çerçeve-3'ün (θ4 dönmeden önceki) içinde TCP konumu
    W = homog(np.eye(3), (0, 0, DH["d"][3])) @ homog(rot_x(DH["alpha"][3])) \
        @ dh_A(th5, DH["d"][4], DH["a"][4], DH["alpha"][4]) @ T_TOOL
    wx, wy, wz = W[:3, 3]
    p0 = (np.linalg.inv(T_BASE) @ np.append(p, 1.0))[:3]
    r2 = p0[0] ** 2 + p0[1] ** 2
    if r2 < wz ** 2:
        return []
    Phi = pitch + np.pi / 2                       # θ2+θ3+θ4 (md denk. 6.4)
    sols = []
    for front in (+1, -1):
        R = front * np.sqrt(r2 - wz ** 2)           # = a1 + X
        th1 = np.arctan2(p0[1], p0[0]) - np.arctan2(-wz, R)
        X, Y = R - a1, p0[2] - d1
        u = X - (np.cos(Phi) * wx - np.sin(Phi) * wy)   # bilek (wrist_flex) ekseninin düzlemdeki yeri
        v = Y - (np.sin(Phi) * wx + np.cos(Phi) * wy)
        c3 = (u * u + v * v - a2 * a2 - a3 * a3) / (2 * a2 * a3)
        if abs(c3) > 1 + 1e-12:
            continue
        c3 = np.clip(c3, -1, 1)
        for elbow in (-1, +1):                       # θ3<0: dirsek yukarı (URDF sıfırındaki gibi)
            th3 = elbow * np.arccos(c3)
            th2 = np.arctan2(v, u) - np.arctan2(a3 * np.sin(th3), a2 + a3 * np.cos(th3))
            th4 = Phi - th2 - th3
            q = theta_to_q(np.array([th1, th2, th3, th4, th5]))
            ok = bool(np.all(q >= Q_LOWER - 1e-9) and np.all(q <= Q_UPPER + 1e-9))
            label = ("ön" if front > 0 else "arka") + "/" + ("dirsek-yukarı" if elbow < 0 else "dirsek-aşağı")
            if ok or not check_limits:
                sols.append((q, label, ok))
    return sols


def ik_dls(target, q0=None, mode="pos", pitch=None, roll=None, lam=0.02, tol=1e-7, max_iter=300,
           max_step=0.2, restarts=8, seed=0):
    """Sayısal IK — Damped Least Squares (Levenberg–Marquardt):
        Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e

    target : mode='pos'   -> hedef TCP konumu (3,) [m]                (3 denklem, 5 bilinmeyen: artıklı)
             mode='pose5' -> hedef konum (3,) [m] + 'pitch' γ [rad] (+ isteğe bağlı 'roll' q5 [rad])
                             (4 veya 5 denklem; γ satırı: ∂γ/∂q = [0, s2, s3, s4, 0])
             mode='full'  -> hedef 4x4 poz (6 denklem, 5 bilinmeyen: genelde en-küçük-kareler çözümü)
    q0     : başlangıç (URDF açıları, rad). Verilmezse 0. Yakınsamazsa rastgele yeniden başlatılır.
    döner  : (q [rad], başarılı_mı, toplam_iterasyon, son_hata_normu)
    """
    rng = np.random.default_rng(seed)
    q_start = np.zeros(5) if q0 is None else np.array(q0, float)
    total = 0
    best = (q_start, np.inf)
    for attempt in range(restarts + 1):
        q = q_start.copy() if attempt == 0 else rng.uniform(Q_LOWER, Q_UPPER)
        for it in range(max_iter):
            total += 1
            T = fk(q)
            J = jacobian(q)
            e_p = (np.asarray(target, float)[:3, 3] if mode == "full" else np.asarray(target, float)) - T[:3, 3]
            if mode == "pos":
                e, Jt = e_p, J[:3]
            elif mode == "pose5":
                rows = [J[:3], np.array([[0, DH["s"][1], DH["s"][2], DH["s"][3], 0]])]
                eg = (pitch - tool_pitch(q) + np.pi) % (2 * np.pi) - np.pi
                es = [e_p, [eg]]
                if roll is not None:
                    rows.append(np.array([[0, 0, 0, 0, 1.0]])); es.append([roll - q[4]])
                e, Jt = np.concatenate(es), np.vstack(rows)
            elif mode == "full":
                Re = np.asarray(target, float)[:3, :3] @ T[:3, :3].T
                e_o = 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
                e, Jt = np.concatenate([e_p, e_o]), J
            else:
                raise ValueError(mode)
            n = np.linalg.norm(e)
            if n < best[1]:
                best = (q.copy(), n)
            if n < tol:
                return q, True, total, float(n)
            dq = Jt.T @ np.linalg.solve(Jt @ Jt.T + lam ** 2 * np.eye(Jt.shape[0]), e)
            m = np.abs(dq).max()
            if m > max_step:                      # adım sınırlama: büyük sıçramaları engeller
                dq *= max_step / m
            q = np.clip(q + dq, Q_LOWER, Q_UPPER)  # eklem limitlerine kırp
        if mode == "full":                         # 'full' görev genelde tam sağlanamaz: tek deneme yeter
            break
    return best[0], False, total, float(best[1])


# ----------------------------------------------------------------------------------------------
# 7) Dinamik:  τ = M(q) q̈ + C(q,q̇) q̇ + G(q)
# ----------------------------------------------------------------------------------------------
def _inertia_matrix(I6):
    ixx, ixy, ixz, iyy, iyz, izz = I6
    return np.array([[ixx, ixy, ixz], [ixy, iyy, iyz], [ixz, iyz, izz]])


def _bodies(q, q_gripper=0.0, payload=0.0):
    """Her hareketli eklem i için o eklemin TAŞIDIĞI (child) gövde(ler): [(m, p_com, I_world), ...].
    VARSAYIM-4: gripper çenesi verilen q_gripper açısında kilitli, gripper_link'e katı bağlı sayılır.
    VARSAYIM-5: yük (payload) TCP'de noktasal kütle."""
    L = urdf_fk_all(q, ideal=True, q_gripper=q_gripper)
    per_joint = []
    for i, link in enumerate(CHILD_LINK):
        names = [link] + (["moving_jaw"] if i == 4 else [])
        lst = []
        for n in names:
            m, c, I6 = URDF_INERTIA[n]
            T = L[n]
            R = T[:3, :3]
            lst.append((m, (T @ np.append(c, 1))[:3], R @ _inertia_matrix(I6) @ R.T))
        if i == 4 and payload > 0:
            lst.append((payload, L["tcp"][:3, 3], np.zeros((3, 3))))
        per_joint.append(lst)
    return per_joint


def _joint_axes(q):
    """Her eklemin dünya (base_link) çerçevesindeki ekseni z_i ve üzerindeki bir nokta o_i (URDF yönüyle)."""
    L = urdf_fk_all(q, ideal=True)
    return [(L[CHILD_LINK[i]][:3, 2], L[CHILD_LINK[i]][:3, 3]) for i in range(5)]


def rnea(q, qd, qdd, gravity=G0, payload=0.0, q_gripper=0.0, armature=0.0):
    """Recursive Newton–Euler (dünya çerçevesinde vektörler) -> eklem torkları τ (5,) [N·m].
    τ_i, URDF eksen yönünde motorun uygulaması gereken torktur."""
    q, qd, qdd = (np.asarray(x, float) for x in (q, qd, qdd))
    axes = _joint_axes(q)
    bodies = _bodies(q, q_gripper, payload)
    # ileri özyineleme: açısal hız/ivme ve eklem orijin ivmeleri
    w = np.zeros(3); wd = np.zeros(3)
    a_o = np.array([0.0, 0.0, gravity])        # tabanı +g ile yukarı ivmelendirmek = yerçekimi
    o_prev = axes[0][1]
    W, WD, AO = [], [], []
    for i in range(5):
        z, o = axes[i]
        a_o = a_o + np.cross(wd, o - o_prev) + np.cross(w, np.cross(w, o - o_prev))
        wd = wd + z * qdd[i] + np.cross(w, z * qd[i])
        w = w + z * qd[i]
        W.append(w.copy()); WD.append(wd.copy()); AO.append(a_o.copy())
        o_prev = o
    # geri özyineleme: kuvvet/moment (eklem orijini etrafında)
    tau = np.zeros(5)
    f_next = np.zeros(3); n_next = np.zeros(3); o_next = None
    for i in reversed(range(5)):
        z, o = axes[i]
        f = f_next.copy()
        n = n_next + (np.cross(o_next - o, f_next) if o_next is not None else 0.0)
        for (m, pc, Iw) in bodies[i]:
            r = pc - o
            a_c = AO[i] + np.cross(WD[i], r) + np.cross(W[i], np.cross(W[i], r))
            F = m * a_c
            f = f + F
            n = n + np.cross(r, F) + Iw @ WD[i] + np.cross(W[i], Iw @ W[i])
        tau[i] = n @ z
        f_next, n_next, o_next = f, n, o
    return tau + armature * qdd                    # motor rotor ataleti (diyagonal) — varsayılan 0


def gravity_torques(q, payload=0.0, q_gripper=0.0):
    """G(q) [N·m]: kolu q'da HAREKETSİZ tutmak için gereken eklem torkları (URDF eksen yönünde).
    Jacobian formu: G = Σ_j J_{v,c_j}ᵀ (m_j g ẑ)  (md denk. 8.6)."""
    G = np.zeros(5)
    for i_body, lst in enumerate(_bodies(q, q_gripper, payload)):
        for (m, pc, Iw) in lst:
            Jc = jacobian_urdf_point(q, pc, upto=i_body + 1)
            G += Jc[:3].T @ np.array([0.0, 0.0, m * G0])
    return G


def jacobian_urdf_point(q, point, upto=5):
    """Bir noktanın (ilk 'upto' eklemle hareket eden) doğrusal+açısal Jacobian'ı, URDF eksen yönleriyle."""
    J = np.zeros((6, 5))
    for i, (z, o) in enumerate(_joint_axes(q)[:upto]):
        J[:3, i] = np.cross(z, point - o)
        J[3:, i] = z
    return J


def mass_matrix(q, q_gripper=0.0, payload=0.0, armature=0.0):
    """M(q) (5x5) — Lagrange formu: M = Σ m Jvᵀ Jv + Jωᵀ I Jω  (+ armature·I, varsayılan 0)."""
    M = armature * np.eye(5)
    for i_body, lst in enumerate(_bodies(q, q_gripper, payload)):
        for (m, pc, Iw) in lst:
            Jc = jacobian_urdf_point(q, pc, upto=i_body + 1)
            M += m * Jc[:3].T @ Jc[:3] + Jc[3:].T @ Iw @ Jc[3:]
    return M


def coriolis_matrix(q, qd, h=1e-6):
    """C(q,q̇) — Christoffel sembolleriyle (∂M/∂q merkezi sonlu farkla):
    c_kj = Σ_i ½ (∂M_kj/∂q_i + ∂M_ki/∂q_j − ∂M_ij/∂q_k) q̇_i."""
    q = np.asarray(q, float)
    dM = np.zeros((5, 5, 5))
    for i in range(5):
        e = np.zeros(5); e[i] = h
        dM[i] = (mass_matrix(q + e) - mass_matrix(q - e)) / (2 * h)
    C = np.zeros((5, 5))
    for k in range(5):
        for j in range(5):
            C[k, j] = sum(0.5 * (dM[i][k, j] + dM[j][k, i] - dM[k][i, j]) * qd[i] for i in range(5))
    return C


# ----------------------------------------------------------------------------------------------
# 8) LeRobot birim dönüşümleri
# ----------------------------------------------------------------------------------------------
def lerobot_deg_to_q(deg5):
    """LeRobot so101_follower (use_degrees=True, güncel varsayılan) 'shoulder_pan.pos' ... 'wrist_roll.pos'
    DERECE değerleri -> URDF q [rad].  LeRobot'un kendi RobotKinematics sınıfı da tam olarak
    np.deg2rad(...) yapıp so101_new_calib.urdf'ye verir (işaret değişimi yok)."""
    return np.deg2rad(np.asarray(deg5, float))


def q_to_lerobot_deg(q):
    return np.rad2deg(np.asarray(q, float))


def lerobot_m100_to_deg(norm, range_min, range_max, resolution=4096):
    """Eski mod (use_degrees=False, RANGE_M100_100): -100..100 -> derece.
    LeRobot: raw = (norm+100)/200·(max−min)+min ;  derece = (raw − (min+max)/2)·360/(res−1)
    => derece = norm · (max−min)/200 · 360/4095   (range_min/max: kalibrasyon JSON'undan)."""
    return np.asarray(norm, float) * (np.asarray(range_max) - np.asarray(range_min)) / 200.0 * 360.0 / (resolution - 1)


# ----------------------------------------------------------------------------------------------
# 9) Çalışma uzayı
# ----------------------------------------------------------------------------------------------
def workspace_samples(n=20000, seed=0):
    rng = np.random.default_rng(seed)
    Q = rng.uniform(Q_LOWER, Q_UPPER, size=(n, 5))
    return Q, np.array([fk(q)[:3, 3] for q in Q])


# ----------------------------------------------------------------------------------------------
# 10) SELF-TEST
# ----------------------------------------------------------------------------------------------
def _check_urdf_file():
    """Kod içindeki URDF sabitlerinin kaynaklar/so101_new_calib.urdf ile birebir aynı olduğunu doğrular."""
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "kaynaklar", "so101_new_calib.urdf")
    if not os.path.exists(path):
        print("  [ATLANDI] URDF dosyası bulunamadı:", path)
        return True
    root = ET.parse(path).getroot()
    J = {j.get("name"): j for j in root.findall("joint")}
    ok = True
    for (name, xyz, rpy, axis, lo, hi) in URDF_JOINTS:
        j = J[name]
        fx = tuple(map(float, j.find("origin").get("xyz").split()))
        fr = tuple(map(float, j.find("origin").get("rpy").split()))
        lim = j.find("limit")
        ok &= np.allclose(fx, xyz, atol=0) and np.allclose(fr, rpy, atol=0)
        ok &= float(lim.get("lower")) == lo and float(lim.get("upper")) == hi
    links = {l.get("name"): l for l in root.findall("link")}
    for key, ln in [(k, k) for k in CHILD_LINK + ["base_link"]] + [("moving_jaw", "moving_jaw_so101_v1_link")]:
        inn = links[ln].find("inertial")
        ok &= float(inn.find("mass").get("value")) == URDF_INERTIA[key][0]
    print("  URDF sabitleri dosyayla birebir aynı:", ok)
    return ok


def self_test(verbose=True):
    np.set_printoptions(precision=5, suppress=True)
    rng = np.random.default_rng(12345)
    allok = True
    print("=" * 78)
    print("SO-101 KINEMATIK/DINAMIK SELF-TEST")
    print("=" * 78)
    allok &= _check_urdf_file()

    # (1) DH FK  ==  URDF zinciri FK
    print("\n[1] DH tabanlı FK ile URDF origin xyz/rpy zinciri karşılaştırması (rastgele 1000 açı)")
    worst_p, worst_R, worst_raw, worst_mdh = 0.0, 0.0, 0.0, 0.0
    for _ in range(1000):
        q = rng.uniform(Q_LOWER, Q_UPPER)
        Td, Tu = fk(q), urdf_fk(q, ideal=True)
        worst_p = max(worst_p, np.linalg.norm(Td[:3, 3] - Tu[:3, 3]))
        worst_R = max(worst_R, np.abs(Td[:3, :3] - Tu[:3, :3]).max())
        worst_mdh = max(worst_mdh, np.abs(fk_mdh(q) - Td).max())
        worst_raw = max(worst_raw, np.linalg.norm(Td[:3, 3] - urdf_fk(q, ideal=False)[:3, 3]))
    ok1 = worst_p < 1e-9 and worst_R < 1e-9 and worst_mdh < 1e-12
    allok &= ok1
    print(f"    max |Δp| = {worst_p:.3e} m , max |ΔR| = {worst_R:.3e}  -> {'GEÇTİ' if ok1 else 'KALDI'} (eşik 1e-9)")
    print(f"    Modified DH FK ile standart DH FK farkı: {worst_mdh:.1e}")
    print(f"    (bilgi) ham URDF sayılarıyla (1.5708≠π/2) fark: max {worst_raw*1e6:.2f} µm  [VARSAYIM-1'in etkisi]")

    # (2) Jacobian == sonlu fark
    print("\n[2] Geometrik Jacobian'ın sayısal türevle doğrulanması")
    errJ = 0.0
    for _ in range(50):
        q = rng.uniform(Q_LOWER, Q_UPPER); J = jacobian(q); h = 1e-7
        for i in range(5):
            e = np.zeros(5); e[i] = h
            Tp, Tm = fk(q + e), fk(q - e)
            dp = (Tp[:3, 3] - Tm[:3, 3]) / (2 * h)
            dR = (Tp[:3, :3] - Tm[:3, :3]) / (2 * h) @ fk(q)[:3, :3].T
            w = np.array([dR[2, 1], dR[0, 2], dR[1, 0]])
            errJ = max(errJ, np.abs(dp - J[:3, i]).max(), np.abs(w - J[3:, i]).max())
    ok2 = errJ < 1e-6; allok &= ok2
    print(f"    max hata = {errJ:.2e}  -> {'GEÇTİ' if ok2 else 'KALDI'}")

    # (3) Analitik IK
    print("\n[3] Analitik IK (konum + pitch + roll) gidiş-dönüş testi")
    errIK, n_ok, n_tot = 0.0, 0, 0
    for _ in range(300):
        q = rng.uniform(Q_LOWER, Q_UPPER)
        T = fk(q); p, g = T[:3, 3], tool_pitch(q)
        sols = ik_analytic(p, g, q[4], check_limits=False)
        n_tot += 1
        if not sols:
            continue
        best = min(np.linalg.norm(fk(s[0])[:3, 3] - p) + abs(tool_pitch(s[0]) - g) for s in sols)
        if any(np.allclose(theta_to_q(q_to_theta(s[0])), theta_to_q(q_to_theta(q)), atol=1e-6) for s in sols):
            n_ok += 1
        errIK = max(errIK, best)
    ok3 = errIK < 1e-9 and n_ok == n_tot; allok &= ok3
    print(f"    {n_ok}/{n_tot} örnekte orijinal q çözümler arasında; max FK(IK) hatası {errIK:.2e} -> {'GEÇTİ' if ok3 else 'KALDI'}")

    # (4) DLS IK
    print("\n[4] DLS sayısal IK (sadece konum) — rastgele erişilebilir hedefler")
    succ, iters = 0, []
    for _ in range(100):
        qt = rng.uniform(Q_LOWER * 0.8, Q_UPPER * 0.8)
        pt = fk(qt)[:3, 3]
        qs, ok, it, err = ik_dls(pt, q0=np.zeros(5), mode="pos")
        succ += ok; iters.append(it)
    ok4 = succ >= 95; allok &= ok4
    print(f"    başarı {succ}/100, ortalama iterasyon {np.mean(iters):.1f} -> {'GEÇTİ' if ok4 else 'KALDI'}")
    qt = np.array([0.3, 0.2, 0.4, 0.5, 0.1]); Tt = fk(qt)
    qs, ok, it, err = ik_dls(Tt[:3, 3], q0=np.zeros(5), mode="pose5", pitch=tool_pitch(qt), roll=qt[4])
    print(f"    pose5 örneği: başarı={ok}, iter={it}, |e|={err:.1e}, pitch hedef/sonuç = "
          f"{np.degrees(tool_pitch(qt)):.3f}°/{np.degrees(tool_pitch(qs)):.3f}°")

    # (5) Dinamik tutarlılık
    print("\n[5] Dinamik: RNEA ↔ Lagrange (M, G) ↔ Christoffel C tutarlılığı")
    eG = eM = eC = eS = 0.0
    for _ in range(20):
        q = rng.uniform(Q_LOWER, Q_UPPER); qd = rng.normal(size=5); qdd = rng.normal(size=5)
        G = gravity_torques(q)
        eG = max(eG, np.abs(rnea(q, np.zeros(5), np.zeros(5)) - G).max())
        Mr = np.column_stack([rnea(q, np.zeros(5), np.eye(5)[i], gravity=0.0) for i in range(5)])
        M = mass_matrix(q)
        eM = max(eM, np.abs(Mr - M).max())
        C = coriolis_matrix(q, qd)
        tau = rnea(q, qd, qdd)
        eC = max(eC, np.abs(tau - (M @ qdd + C @ qd + G)).max())
        # Ṁ − 2C antisimetrik olmalı
        h = 1e-6
        Md = (mass_matrix(q + h * qd) - mass_matrix(q - h * qd)) / (2 * h)
        S = Md - 2 * C
        eS = max(eS, np.abs(S + S.T).max())
    ok5 = eG < 1e-12 and eM < 1e-12 and eC < 1e-7 and eS < 1e-7; allok &= ok5
    print(f"    |G_rnea−G_jac|={eG:.1e}  |M_rnea−M_lag|={eM:.1e}  |τ−(Mq̈+Cq̇+G)|={eC:.1e}  "
          f"|(Ṁ−2C)+(Ṁ−2C)ᵀ|={eS:.1e} -> {'GEÇTİ' if ok5 else 'KALDI'}")

    print("\nGENEL SONUÇ:", "TÜM TESTLER GEÇTİ" if allok else "BAZI TESTLER KALDI")
    return allok


def demo():
    np.set_printoptions(precision=4, suppress=True)
    print("\n" + "=" * 78 + "\nÖRNEK ÇIKTILAR\n" + "=" * 78)
    print("DH tablosu (standart):  i | d [m] | a [m] | α [°] | θoff [°] | s")
    for i in range(5):
        print(f"   {i+1} {JOINT_NAMES[i]:13s} {DH['d'][i]:.7f} {DH['a'][i]:.7f} {np.degrees(DH['alpha'][i]):6.1f}"
              f" {np.degrees(DH['theta_off'][i]):10.5f} {int(DH['s'][i]):+d}")
    print("T_TOOL =\n", T_TOOL)
    T0 = fk(np.zeros(5))
    print("\nq=0 (LeRobot sıfırı) TCP konumu [m]:", T0[:3, 3], " pitch [°]:", np.degrees(tool_pitch(np.zeros(5))))

    # yatay uzanmış poz: θ2 = θ3 = 0, Φ = π/2 (yaklaşma yatay)
    q_h = theta_to_q(np.array([0.0, 0.0, 0.0, np.pi / 2, 0.0]))
    q_h[4] = 0.0
    T = fk(q_h)
    print("\nYATAY UZANMIŞ POZ: q [rad] =", q_h, " q [°] =", np.degrees(q_h))
    print("   TCP [m] =", T[:3, 3], " omuz-lift eksenine yatay mesafe = %.4f m" % (T[:3, 3][0] - 0.0692345))
    for pay in (0.0, 0.1, 0.2, 0.3):
        G = gravity_torques(q_h, payload=pay)
        print(f"   yük {pay:.1f} kg -> G(q) [N·m] = {G}   omuz_lift %{100*abs(G[1])/(30*KGCM_TO_NM):.0f} (12V stall)")
    G = gravity_torques(q_h)
    stall12, rated12, stall7 = 30 * KGCM_TO_NM, 10 * KGCM_TO_NM, 19.5 * KGCM_TO_NM
    # TCP'de taşınabilecek maks. statik yük (omuz_lift'e göre)
    Jt = jacobian_urdf_point(q_h, T[:3, 3])
    arm = abs(Jt[2, 1])          # 1 kg·g kuvvetin omuz-lift'teki moment kolu
    for lbl, lim in (("12V stall", stall12), ("12V nominal*", rated12), ("7.4V stall", stall7)):
        print(f"   {lbl:12s} {lim:.3f} N·m -> TCP'de maks. statik yük ≈ {(lim - abs(G[1])) / (G0 * arm):.3f} kg")
    print("   (*) nominal 10 kg·cm değeri VARSAYIM-7'dir (ikincil kaynak).")

    Q, P = workspace_samples()
    r = np.hypot(P[:, 0] - T_BASE[0, 3], P[:, 1] - T_BASE[1, 3])
    d_sh = np.linalg.norm(P - np.array([0.0692345, 0, 0.1166]), axis=1)
    print(f"\nÇalışma uzayı (20000 örnek): pan eksenine maks yatay mesafe {r.max():.4f} m, "
          f"z aralığı [{P[:,2].min():.4f}, {P[:,2].max():.4f}] m, omuz noktasına maks uzaklık {d_sh.max():.4f} m")

    # tekillik örnekleri
    # Tekillik: 5-boyutlu görev Jacobian'ı  J_task = [J_v ; ∂γ/∂q ; ∂q5/∂q]  (5x5, kare)
    def J_task(q):
        return np.vstack([jacobian(q)[:3], [0, DH["s"][1], DH["s"][2], DH["s"][3], 0], [0, 0, 0, 0, 1.0]])
    for lbl, th in (("genel poz            ", [0.2, 0.9, -1.0, 1.2, 0.0]),
                    ("θ3=0 (dirsek dümdüz) ", [0.2, 0.5, 0.0, 1.0, 0.0]),
                    ("θ3=π (kol katlanmış) ", [0.2, 0.5, np.pi, 1.0, 0.0])):
        q_s = theta_to_q(np.array(th))
        sv = np.linalg.svd(J_task(q_s), compute_uv=False)
        print(f"Tekillik analizi {lbl}: det(J_task)={np.linalg.det(J_task(q_s)):+.2e}, σ_min={sv.min():.2e}")
    # Omuz tekilliği: TCP'nin pan eksenine yatay uzaklığı = yanal ofset |w_z| (yani DH: a1 + X = 0).
    # θ3 = −1.5 rad ve Φ = 0 sabitken θ2'yi ikiye bölme (bisection) ile bu koşula getiriyoruz.
    a1, a2, a3 = DH["a"][0], DH["a"][1], DH["a"][2]
    W = homog(np.eye(3), (0, 0, DH["d"][3])) @ homog(rot_x(DH["alpha"][3])) @ dh_A(0.0, DH["d"][4], 0, 0) @ T_TOOL
    wx, wy = W[0, 3], W[1, 3]
    th3, Phi = -1.5, 0.0
    Rf = lambda t2: a1 + a2 * np.cos(t2) + a3 * np.cos(t2 + th3) + wx * np.cos(Phi) - wy * np.sin(Phi)
    lo, hi = 0.5, 3.0
    for _ in range(200):
        mid = 0.5 * (lo + hi)
        lo, hi = (mid, hi) if np.sign(Rf(mid)) == np.sign(Rf(lo)) else (lo, mid)
    q_s = theta_to_q(np.array([0.0, lo, th3, Phi - lo - th3, 0.0]))
    print(f"Tekillik analizi omuz (TCP pan ekseni hizasında) : σ_min(J_task)="
          f"{np.linalg.svd(J_task(q_s), compute_uv=False).min():.2e}")

    print("\nAnalitik IK örneği: p=(0.25, 0.05, 0.10) m, pitch=-60°, roll=0")
    for q, lbl, ok in ik_analytic(np.array([0.25, 0.05, 0.10]), np.radians(-60), 0.0, check_limits=False):
        print(f"   {lbl:20s} limit_içi={ok}  q[°]={np.degrees(q)}  FK={fk(q)[:3,3]}")


if __name__ == "__main__":
    import sys
    try:                                   # Windows konsolunda (cp1254/cp857) θ, σ, Δ gibi karakterler için
        sys.stdout.reconfigure(encoding="utf-8")
    except Exception:
        pass
    ok = self_test()
    demo()
    raise SystemExit(0 if ok else 1)
