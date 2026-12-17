"""
05_ileri_kinematik_canli.py — Canlı eklem açılarından uç efektörün (tutucu ucu) konumunu
ve yönelimini hesaplayıp yazar (ileri kinematik, URDF tabanlı).

Çalıştırma:
    python 05_ileri_kinematik_canli.py                # follower, tork açık (kol durur)
    python 05_ileri_kinematik_canli.py --tork-kapali  # follower'ı elle gezdirin (KOLU TUTUN!)
    python 05_ileri_kinematik_canli.py --leader       # leader kolu elle gezdirin (en güvenlisi)
    python 05_ileri_kinematik_canli.py --ciz          # + 3B çubuk model penceresi
    python 05_ileri_kinematik_canli.py --sim          # ROBOTSUZ: sahte hareket + 3B çizim
    python 05_ileri_kinematik_canli.py --sim --kaydirici   # ROBOTSUZ: kaydırıcılarla eklemleri oynatın
Durdurmak için: Ctrl+C

Çıktı: x, y, z [mm] base_link çerçevesinde (taban motorunun altı, z yukarı, x ileri),
       roll/pitch/yaw [derece].

KALİBRASYON KONTROLÜ (önemli): Kolu sıfır pozuna getirin (üst kol dik yukarı, ön kol ve
bilek yatay ileri, README'ye bakın). Bu pozda tüm açılar ~0 ve uç yaklaşık
x≈391 mm, y≈0, z≈227 mm olmalı. Bir eklemi elle + yönde çevirdiğinizde çizimdeki model
ters yöne dönüyorsa so101/kinematik.py içindeki YON sözlüğünde o eklemi -1 yapın.
"""

import argparse
import math
import time

import numpy as np

from so101.kinematik import SO101Kinematik, R_to_rpy, lerobot_to_model
from so101.robot import FollowerKol, HizSinirlayici, LeaderKol


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="robot olmadan (sahte kol + 3B çizim)")
    ap.add_argument("--kaydirici", action="store_true", help="--sim ile: kaydırıcılı etkileşimli pencere")
    ap.add_argument("--leader", action="store_true", help="leader kolu oku")
    ap.add_argument("--tork-kapali", action="store_true", help="follower torkunu kapat")
    ap.add_argument("--ciz", action="store_true", help="3B çizim aç (--sim'de otomatik açık)")
    ap.add_argument("--hz", type=float, default=10.0)
    ap.add_argument("--sure", type=float, default=0, help="saniye sonra dur (0 = sonsuz)")
    ap.add_argument("--png", default="", help="çıkışta çizimi bu PNG dosyasına kaydet")
    args = ap.parse_args()

    if args.sim and args.kaydirici:
        from so101.gorsel import _kaydiricili_demo
        _kaydiricili_demo()
        return

    kin = SO101Kinematik()
    gorsel = None
    if args.sim or args.ciz:
        from so101.gorsel import CubukGorsel
        gorsel = CubukGorsel(kin, baslik="05 ileri kinematik")

    if args.leader:
        kol = LeaderKol(sim=args.sim)
    else:
        kol = FollowerKol(sim=args.sim)
        if args.sim:
            kol.robot.hareketli = True  # sahte kol kendi kendine hareket etsin

    with kol:
        if args.tork_kapali and not args.leader:
            print("Tork KAPATILIYOR — kolu tutun!")
            kol.tork(False)
        hs = HizSinirlayici(args.hz)
        t0 = time.perf_counter()
        q = None
        print(f"{'zaman':>6s} | {'x':>7s} {'y':>7s} {'z':>7s} [mm] | {'roll':>7s} {'pitch':>7s} {'yaw':>7s} [°]")
        try:
            while True:
                d = kol.oku()
                q = lerobot_to_model(d)
                T = kin.fk(q)
                p = T[:3, 3] * 1000
                rpy = np.degrees(R_to_rpy(T[:3, :3]))
                print(f"{time.perf_counter() - t0:6.1f} | {p[0]:7.1f} {p[1]:7.1f} {p[2]:7.1f}      |"
                      f" {rpy[0]:7.1f} {rpy[1]:7.1f} {rpy[2]:7.1f}")
                if gorsel:
                    gorsel.guncelle(q, metin=f"tutucu={d.get('gripper', math.nan):.0f}")
                if args.sure and time.perf_counter() - t0 > args.sure:
                    break
                hs.bekle()
        finally:
            if gorsel and args.png and q is not None:
                gorsel.guncelle(q, zorla=True)
                gorsel.kaydet(args.png)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nDurduruldu.")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
