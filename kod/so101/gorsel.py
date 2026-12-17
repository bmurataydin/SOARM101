"""
so101/gorsel.py — matplotlib ile SO-101'in 3B çubuk modelini çizer (robot gerekmez).

NE YAPAR?
    URDF kinematiğinden eklem merkezlerini hesaplar ve bunları çizgilerle birleştirir.
    İsteğe bağlı olarak hedef noktayı, planlanan yolu ve uç efektörün izini gösterir.

Kullanım (scriptlerin --sim modu bunu otomatik yapar):
    from so101.gorsel import CubukGorsel
    g = CubukGorsel()
    g.guncelle_lerobot({"shoulder_pan": 10, "shoulder_lift": -20, ...})

Tek başına deneme (kaydırıcılarla eklemleri oynatın):
    python -m so101.gorsel

Not: Pencere kapatılırsa çizim sessizce durur, program çalışmaya devam eder.
Ekransız ortamda (MPLBACKEND=Agg) çizimler sadece kaydet() ile PNG'ye yazılır.
"""

from __future__ import annotations

import time

import matplotlib
import matplotlib.pyplot as plt
import numpy as np

from so101.kinematik import EKLEMLER, SO101Kinematik, lerobot_to_model


class CubukGorsel:
    def __init__(self, kin: SO101Kinematik | None = None, baslik="SO-101 simülasyon", min_aralik_s=0.05):
        self.kin = kin or SO101Kinematik()
        self.min_aralik_s = min_aralik_s   # en fazla ~20 FPS çiz (döngüyü yavaşlatmasın)
        self._son_cizim = 0.0
        self.iz = []                       # uç efektörün geçtiği noktalar
        self.etkilesimli = matplotlib.get_backend().lower() not in ("agg", "pdf", "svg", "ps", "cairo")
        plt.ion()
        self.fig = plt.figure(baslik, figsize=(7, 6))
        self.ax = self.fig.add_subplot(111, projection="3d")
        self.hedef = None
        self.yol = None
        self._kapandi = False
        self.fig.canvas.mpl_connect("close_event", lambda e: setattr(self, "_kapandi", True))

    def hedef_ayarla(self, hedef=None, yol=None):
        """Hedef nokta [x,y,z] ve/veya yol (N x 3) çizime eklenir."""
        self.hedef = None if hedef is None else np.asarray(hedef)
        self.yol = None if yol is None else np.asarray(yol)

    def guncelle_lerobot(self, lerobot_deg: dict, metin="", zorla=False):
        """LeRobot birimli sözlükten (derece) çizer."""
        self.guncelle(lerobot_to_model(lerobot_deg), metin=metin, zorla=zorla)

    def guncelle(self, q_rad, metin="", zorla=False):
        """Model açılarından (radyan, 5) çizer."""
        if self._kapandi:
            return
        noktalar = self.kin.cubuk_noktalari(q_rad)
        self.iz.append(noktalar[-1])
        self.iz = self.iz[-300:]
        simdi = time.perf_counter()
        if not zorla and simdi - self._son_cizim < self.min_aralik_s:
            return
        self._son_cizim = simdi

        ax = self.ax
        ax.cla()
        ax.plot(noktalar[:, 0], noktalar[:, 1], noktalar[:, 2], "-o", lw=4, ms=6, color="tab:blue")
        ax.scatter(*noktalar[-1], s=60, color="tab:red", label="uç (gripper_frame)")
        iz = np.array(self.iz)
        ax.plot(iz[:, 0], iz[:, 1], iz[:, 2], ":", color="tab:gray", lw=1)
        if self.yol is not None:
            ax.plot(self.yol[:, 0], self.yol[:, 1], self.yol[:, 2], "--", color="tab:green", label="plan")
        if self.hedef is not None:
            ax.scatter(*self.hedef, s=80, marker="x", color="tab:green", label="hedef")
        # zemin ve eksenler
        ax.plot([0, 0.1], [0, 0], [0, 0], color="r"); ax.plot([0, 0], [0, 0.1], [0, 0], color="g")
        ax.set_xlim(-0.45, 0.45); ax.set_ylim(-0.45, 0.45); ax.set_zlim(0, 0.5)
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
        try:
            ax.set_box_aspect((0.9, 0.9, 0.5))
        except Exception:
            pass
        p = noktalar[-1]
        ax.set_title(f"uç: x={p[0]:.3f} y={p[1]:.3f} z={p[2]:.3f} m\n{metin}", fontsize=9)
        ax.legend(loc="upper left", fontsize=8)
        if self.etkilesimli:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
            plt.pause(0.001)

    def kaydet(self, dosya):
        self.fig.savefig(dosya, dpi=90)
        print(f"[gorsel] çizim kaydedildi: {dosya}")

    def acik_tut(self):
        """Program sonunda pencereyi açık tutar (kapatılana kadar bekler)."""
        if self.etkilesimli and not self._kapandi:
            print("[gorsel] Pencereyi kapatınca program biter.")
            plt.ioff()
            plt.show()


def _kaydiricili_demo():
    """Her eklem için bir kaydırıcı; uç konumunu canlı gösterir."""
    from matplotlib.widgets import Slider

    kin = SO101Kinematik()
    g = CubukGorsel(kin, min_aralik_s=0.0)
    g.fig.subplots_adjust(bottom=0.35)
    kaydiricilar = []
    for i, ad in enumerate(EKLEMLER):
        ax = g.fig.add_axes([0.2, 0.25 - i * 0.045, 0.6, 0.03])
        kaydiricilar.append(Slider(ax, ad, np.degrees(kin.alt[i]), np.degrees(kin.ust[i]), valinit=0.0))

    def degisti(_):
        g.guncelle_lerobot({ad: s.val for ad, s in zip(EKLEMLER, kaydiricilar)}, zorla=True)

    for s in kaydiricilar:
        s.on_changed(degisti)
    degisti(None)
    g.acik_tut()


if __name__ == "__main__":
    _kaydiricili_demo()
