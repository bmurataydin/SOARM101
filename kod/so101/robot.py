"""
so101/robot.py — LeRobot SO-101 sınıflarını saran ince, güvenlik odaklı katman.

NE YAPAR?
    * FollowerKol : motorlu kol (SO101Follower). baglan / oku / gonder / rampali_git / guvenli_kapat
    * LeaderKol   : elle tutulan kol (SO101Leader). baglan / oku / kapat
    * sim=True verilirse donanım YERİNE bellekte çalışan sahte kol kullanılır
      (robot bağlı değilken tüm scriptleri denemek için; isteğe bağlı 3B çizim).
    * Her gönderilen hedef: (1) config.EKLEM_LIMITLERI ile kırpılır,
      (2) LeRobot'un max_relative_target sınırından da geçer.
    * HizSinirlayici: döngüyü sabit frekansta (Hz) tutar.

Doğrudan çalıştırılmaz; scriptler içinden kullanılır:
    from so101.robot import FollowerKol
    with FollowerKol() as kol:          # çıkışta (Ctrl+C dahil) tork otomatik kapanır
        print(kol.oku())

AÇI BİRİMLERİ: LeRobot birimleri. Kol eklemleri derece (use_degrees=True),
tutucu 0..100. Sözlük anahtarları ".pos" OLMADAN: {"shoulder_pan": 12.0, ...}.
LeRobot'a giderken ".pos" eklenir ("shoulder_pan.pos") — LeRobot'un beklediği format.

DOĞRULANAN LeRobot API'si (github.com/huggingface/lerobot, main dalı, 2026):
    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    SO101FollowerConfig(port, id, use_degrees=True, max_relative_target=None,
                        disable_torque_on_disconnect=True, cameras={}, ...)
    robot.connect(calibrate=True); robot.get_observation() -> {"shoulder_pan.pos": ...}
    robot.send_action({...".pos": ...}) -> gerçekten gönderilen eylem; robot.disconnect()
    leader.get_action() -> {"shoulder_pan.pos": ...}; leader.connect() torku KAPATIR.
    Eski sürümlerde modül yolu lerobot.robots.so101_follower / lerobot.teleoperators.so101_leader
    idi; ikisi de denenir.
"""

from __future__ import annotations

import math
import os
import sys
import time

# kod/ klasörünü import yoluna ekle (config.py oradadır)
_KOD = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _KOD not in sys.path:
    sys.path.insert(0, _KOD)

import config  # noqa: E402
from so101.kinematik import TUM_MOTORLAR  # noqa: E402


# ---------------------------------------------------------------------------
# LeRobot'u yükleme (kurulu değilse anlaşılır hata)
# ---------------------------------------------------------------------------
_KURULUM_MESAJI = (
    "LeRobot (Feetech destekli) bulunamadı.\n"
    "Kurulum (Python 3.12 ortamında):\n"
    "    conda create -y -n lerobot python=3.12\n"
    "    conda activate lerobot\n"
    "    pip install \"lerobot[feetech]\"\n"
    "Robot olmadan denemek için scripti --sim bayrağıyla çalıştırın.\n"
    "Ayrıntı: README.md"
)


def lerobot_follower_siniflari():
    """(SO101Follower, SO101FollowerConfig) döndürür."""
    try:
        from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    except ImportError:
        try:  # eski LeRobot sürümleri (2025)
            from lerobot.robots.so101_follower import SO101Follower, SO101FollowerConfig
        except ImportError as hata:
            raise RuntimeError(_KURULUM_MESAJI + f"\n(Orijinal hata: {hata})") from hata
    return SO101Follower, SO101FollowerConfig


def lerobot_leader_siniflari():
    """(SO101Leader, SO101LeaderConfig) döndürür."""
    try:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    except ImportError:
        try:  # eski LeRobot sürümleri (2025)
            from lerobot.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig
        except ImportError as hata:
            raise RuntimeError(_KURULUM_MESAJI + f"\n(Orijinal hata: {hata})") from hata
    return SO101Leader, SO101LeaderConfig


# ---------------------------------------------------------------------------
# Yardımcılar
# ---------------------------------------------------------------------------
def pos_ekle(d: dict) -> dict:
    """{"shoulder_pan": 1} -> {"shoulder_pan.pos": 1}"""
    return {f"{k}.pos": float(v) for k, v in d.items()}


def pos_sil(d: dict) -> dict:
    """{"shoulder_pan.pos": 1, "kamera": ...} -> {"shoulder_pan": 1} (sadece .pos anahtarları)"""
    return {k[:-4]: float(v) for k, v in d.items() if k.endswith(".pos")}


def limit_kirp(hedef: dict, limitler: dict | None = None) -> dict:
    """Her eklem hedefini [alt, üst] aralığına kırpar."""
    limitler = limitler or config.EKLEM_LIMITLERI
    sonuc = {}
    for k, v in hedef.items():
        alt, ust = limitler.get(k, (-math.inf, math.inf))
        sonuc[k] = min(ust, max(alt, float(v)))
    return sonuc


def adim_kirp(hedef: dict, simdiki: dict, maks_adim: float, tutucu_maks_adim: float | None = None) -> dict:
    """Her eklemin bir döngüde en fazla maks_adim kadar değişmesine izin verir (hız sınırı)."""
    sonuc = {}
    for k, v in hedef.items():
        m = tutucu_maks_adim if (k == "gripper" and tutucu_maks_adim is not None) else maks_adim
        s = simdiki.get(k, v)
        sonuc[k] = s + max(-m, min(m, v - s))
    return sonuc


class HizSinirlayici:
    """Döngüyü sabit frekansta tutar.   hs = HizSinirlayici(30); while True: ...; hs.bekle()"""

    def __init__(self, hz: float):
        self.periyot = 1.0 / hz
        self.sonraki = time.perf_counter() + self.periyot
        self.gecikme_sayisi = 0

    def bekle(self):
        kalan = self.sonraki - time.perf_counter()
        if kalan > 0:
            time.sleep(kalan)
        else:
            self.gecikme_sayisi += 1  # döngü yetişemedi; birikmesin diye zamanı sıfırla
            self.sonraki = time.perf_counter()
        self.sonraki += self.periyot


def yumusak(t: float) -> float:
    """0..1 -> 0..1, başta ve sonda hızı sıfır olan (kosinüs) rampa profili."""
    t = min(1.0, max(0.0, t))
    return 0.5 - 0.5 * math.cos(math.pi * t)


# ---------------------------------------------------------------------------
# Sahte (simülasyon) donanım — LeRobot ile aynı sözlük formatını kullanır
# ---------------------------------------------------------------------------
class _SimDonanim:
    """Komutu anında uygulayan ideal sahte kol. LeRobot robot/teleop arayüzünü taklit eder."""

    def __init__(self, gorsel=None, hareketli=False):
        self.durum = {m: 0.0 for m in TUM_MOTORLAR}
        self.durum["gripper"] = 50.0
        self.gorsel = gorsel
        self.hareketli = hareketli  # leader taklidi: zamanla kendiliğinden hareket eder
        self.t0 = time.perf_counter()
        self.is_connected = False

    def connect(self, calibrate=True):
        self.is_connected = True

    def disconnect(self):
        self.is_connected = False

    def _sinus(self):
        t = time.perf_counter() - self.t0
        return {
            "shoulder_pan": 40 * math.sin(0.5 * t),
            "shoulder_lift": -15 + 20 * math.sin(0.4 * t),
            "elbow_flex": 5 + 20 * math.sin(0.6 * t + 1),
            "wrist_flex": 20 + 25 * math.sin(0.7 * t),
            "wrist_roll": 60 * math.sin(0.3 * t),
            "gripper": 50 + 45 * math.sin(1.0 * t),
        }

    def get_observation(self):
        if self.hareketli:
            self.durum = self._sinus()
        return pos_ekle(self.durum)

    get_action = get_observation  # leader arayüzü

    def send_action(self, eylem):
        self.durum.update(pos_sil(eylem))
        if self.gorsel is not None:
            self.gorsel.guncelle_lerobot(self.durum)
        return eylem


# ---------------------------------------------------------------------------
# Follower (motorlu kol)
# ---------------------------------------------------------------------------
class FollowerKol:
    """
    Motorlu kol. Kullanım:
        with FollowerKol(sim=False) as kol:
            durum = kol.oku()                       # {"shoulder_pan": derece, ..., "gripper": 0..100}
            kol.rampali_git({"elbow_flex": 20})     # yavaşça git
    """

    def __init__(self, port=None, robot_id=None, sim=False, gorsel=None,
                 max_relative_target=None):
        self.sim = sim
        self.port = port or config.FOLLOWER_PORT
        self.robot_id = robot_id or config.FOLLOWER_ID
        self._son_hedef: dict | None = None
        if sim:
            self.robot = _SimDonanim(gorsel=gorsel)
        else:
            SO101Follower, SO101FollowerConfig = lerobot_follower_siniflari()
            cfg = SO101FollowerConfig(
                port=self.port,
                id=self.robot_id,
                use_degrees=config.USE_DEGREES,
                max_relative_target=(max_relative_target if max_relative_target is not None
                                     else config.MAX_RELATIVE_TARGET),
                disable_torque_on_disconnect=True,
            )
            self.robot = SO101Follower(cfg)

    # -- bağlantı --
    def baglan(self):
        ad = "SİMÜLASYON follower" if self.sim else f"follower ({self.port}, id={self.robot_id})"
        print(f"[robot] {ad} bağlanıyor...")
        # calibrate=True: kalibrasyon dosyası yoksa LeRobot etkileşimli kalibrasyonu başlatır.
        # Önceden "lerobot-calibrate" ile kalibre etmeniz önerilir (README).
        self.robot.connect(calibrate=True)
        self._son_hedef = self.oku()
        print("[robot] bağlandı. Tork AÇIK: kol şu anki konumunu tutuyor.")
        return self

    def __enter__(self):
        return self.baglan()

    def __exit__(self, exc_tipi, exc, tb):
        # Ctrl+C (KeyboardInterrupt) -> acil durum: park etmeden hemen tork kapat.
        # Diğer hatalarda (ör. IK planı reddedildi) önce park denenir (PARK_POZU tanımlıysa).
        acil = exc_tipi is not None and issubclass(exc_tipi, KeyboardInterrupt)
        self.guvenli_kapat(park=not acil)
        return False  # hatayı bastırma

    # -- okuma / yazma --
    def oku(self) -> dict:
        """Eklem konumları: {"shoulder_pan": derece, ..., "gripper": 0..100}"""
        return pos_sil(self.robot.get_observation())

    def gonder(self, hedef: dict) -> dict:
        """
        Hedefi limitlere kırpıp gönderir. Kısmi sözlük verilebilir (ör. sadece {"gripper": 0});
        verilmeyen eklemler son hedefte kalır. Gerçekten gönderilen hedefi döndürür.
        """
        if self._son_hedef is None:
            self._son_hedef = self.oku()
        tam = dict(self._son_hedef)
        tam.update({k: float(v) for k, v in hedef.items() if k in TUM_MOTORLAR})
        tam = limit_kirp(tam)
        gonderilen = pos_sil(self.robot.send_action(pos_ekle(tam)))
        self._son_hedef = gonderilen or tam
        return self._son_hedef

    def rampali_git(self, hedef: dict, hiz_deg_s=None, hz=None, yazdir=False):
        """
        Mevcut konumdan hedefe yumuşak (kosinüs profilli) rampa ile gider.
        Süre, en çok değişecek eklem ve hiz_deg_s'ye göre otomatik hesaplanır.
        """
        hiz = hiz_deg_s or config.MAX_HIZ_DEG_S
        hz = hz or config.DONGU_HZ
        bas = self.oku()
        hedef = limit_kirp({**bas, **{k: float(v) for k, v in hedef.items()}})
        sureler = []
        for k in hedef:
            h = config.TUTUCU_MAX_HIZ if k == "gripper" else hiz
            sureler.append(abs(hedef[k] - bas[k]) / h)
        sure = max(sureler + [0.2])
        adim = max(1, int(sure * hz))
        hs = HizSinirlayici(hz)
        for i in range(1, adim + 1):
            s = yumusak(i / adim)
            ara = {k: bas[k] + (hedef[k] - bas[k]) * s for k in hedef}
            self.gonder(ara)
            if yazdir and i % max(1, hz // 5) == 0:
                print("  " + "  ".join(f"{k}={v:7.2f}" for k, v in ara.items()))
            hs.bekle()
        return hedef

    def tork(self, acik: bool):
        """Torku aç/kapa (sadece gerçek robotta)."""
        if self.sim:
            return
        bus = getattr(self.robot, "bus", None)
        if bus is None:
            return
        bus.enable_torque() if acik else bus.disable_torque()

    def guvenli_kapat(self, park: bool = True):
        """
        (İsteğe bağlı) park pozuna yavaşça git, sonra TORKU KAPAT ve bağlantıyı kes.
        Tork kapanınca kol kendi ağırlığıyla düşer: elinizle destekleyin!
        """
        if not getattr(self.robot, "is_connected", True):
            return
        try:
            if park and config.PARK_POZU:
                print("[robot] park pozuna gidiliyor...")
                self.rampali_git(config.PARK_POZU)
        except KeyboardInterrupt:
            print("[robot] park iptal edildi.")
        except Exception as hata:
            print(f"[robot] park sırasında hata: {hata}")
        finally:
            print("[robot] TORK KAPATILIYOR ve bağlantı kesiliyor (kolu destekleyin)...")
            try:
                self.robot.disconnect()  # disable_torque_on_disconnect=True -> tork kapanır
            except Exception as hata:
                print(f"[robot] disconnect hatası: {hata}; tork doğrudan kapatılmaya çalışılıyor")
                try:
                    self.robot.bus.disable_torque()
                except Exception as hata2:
                    print(f"[robot] UYARI: tork kapatılamadı ({hata2}). GÜCÜ ELLE KESİN!")
            print("[robot] kapatıldı.")


# ---------------------------------------------------------------------------
# Leader (elle tutulan kol)
# ---------------------------------------------------------------------------
class LeaderKol:
    """
    Elle hareket ettirilen kol. LeRobot connect() sırasında leader'ın torkunu kapatır,
    böylece elle serbestçe oynatılabilir. sim=True ise kendi kendine sinüs hareketi yapar.
    """

    def __init__(self, port=None, robot_id=None, sim=False):
        self.sim = sim
        self.port = port or config.LEADER_PORT
        self.robot_id = robot_id or config.LEADER_ID
        if sim:
            self.teleop = _SimDonanim(hareketli=True)
        else:
            SO101Leader, SO101LeaderConfig = lerobot_leader_siniflari()
            cfg = SO101LeaderConfig(port=self.port, id=self.robot_id, use_degrees=config.USE_DEGREES)
            self.teleop = SO101Leader(cfg)

    def baglan(self):
        ad = "SİMÜLASYON leader" if self.sim else f"leader ({self.port}, id={self.robot_id})"
        print(f"[robot] {ad} bağlanıyor...")
        self.teleop.connect(calibrate=True)
        print("[robot] leader bağlandı (tork kapalı, elle hareket ettirebilirsiniz).")
        return self

    def oku(self) -> dict:
        return pos_sil(self.teleop.get_action())

    def kapat(self):
        try:
            if getattr(self.teleop, "is_connected", True):
                self.teleop.disconnect()
        except Exception as hata:
            print(f"[robot] leader kapatma hatası: {hata}")

    def __enter__(self):
        return self.baglan()

    def __exit__(self, *a):
        self.kapat()
        return False


def durum_yazi(d: dict) -> str:
    """Eklem sözlüğünü tek satırlık okunaklı metne çevirir."""
    return "  ".join(f"{k}={d[k]:7.2f}" for k in TUM_MOTORLAR if k in d)
