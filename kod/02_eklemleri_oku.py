"""
02_eklemleri_oku.py — Kola bağlanır ve eklem açılarını sürekli ekrana yazar. Hareket ETTİRMEZ.

Çalıştırma:
    python 02_eklemleri_oku.py                 # follower'ı oku (tork açık: kol yerinde durur)
    python 02_eklemleri_oku.py --tork-kapali   # follower torku kapalı: elle oynatıp açıları izleyin
                                               #   (DİKKAT: kol kendi ağırlığıyla düşer, tutun!)
    python 02_eklemleri_oku.py --leader        # leader kolu oku
    python 02_eklemleri_oku.py --sim           # robot olmadan (sahte, hareket eden kol)
Durdurmak için: Ctrl+C

Birimler: kol eklemleri derece (0 = kalibrasyon aralığının ortası), tutucu 0..100.
Bu script, kalibrasyonun doğru olup olmadığını görmek için idealdir: kolu elle
"sıfır pozuna" (README'deki resim) getirdiğinizde tüm açılar 0'a yakın olmalı.
"""

import argparse
import time

from so101.robot import FollowerKol, HizSinirlayici, LeaderKol, durum_yazi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="robot olmadan simülasyon")
    ap.add_argument("--leader", action="store_true", help="follower yerine leader'ı oku")
    ap.add_argument("--tork-kapali", action="store_true", help="follower torkunu kapat (elle oynatmak için)")
    ap.add_argument("--hz", type=float, default=10.0, help="yazdırma frekansı")
    ap.add_argument("--sure", type=float, default=0, help="saniye sonra dur (0 = sonsuz)")
    args = ap.parse_args()

    if args.leader:
        kol = LeaderKol(sim=args.sim)
    else:
        kol = FollowerKol(sim=args.sim)
        if args.sim:  # sim follower'ı da hareketli yap ki ekranda bir şey değişsin
            kol.robot.hareketli = True

    with kol:
        if args.tork_kapali and not args.leader:
            print("Tork KAPATILIYOR — kolu tutun!")
            kol.tork(False)
        hs = HizSinirlayici(args.hz)
        t0 = time.perf_counter()
        print("Okunuyor... (Ctrl+C ile çıkış)")
        while True:
            d = kol.oku()
            print(f"{time.perf_counter() - t0:7.2f}s  {durum_yazi(d)}")
            if args.sure and time.perf_counter() - t0 > args.sure:
                break
            hs.bekle()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nKullanıcı durdurdu.")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
