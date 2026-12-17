"""
07_kayit_oynat.py — Leader kolla bir hareket KAYDEDİN (JSON), sonra follower ile TEKRAR OYNATIN.

Çalıştırma:
    python 07_kayit_oynat.py kaydet --sure 10              # 10 saniye leader kaydı -> kayit.json
    python 07_kayit_oynat.py kaydet --sure 10 --canli      # kayıt sırasında follower da taklit etsin
    python 07_kayit_oynat.py oynat                         # kayit.json'u follower ile oynat
    python 07_kayit_oynat.py oynat --hiz-carpani 0.5       # yarı hızda oynat (ilk deneme için önerilir)
    python 07_kayit_oynat.py oynat --dosya baska.json --tekrar 3
    python 07_kayit_oynat.py kaydet --sim --sure 5 ; python 07_kayit_oynat.py oynat --sim   # robotsuz

JSON biçimi:
    {"hz": 30, "eklemler": [...], "kareler": [{"t": 0.0, "konum": {"shoulder_pan": 1.2, ...}}, ...]}

GÜVENLİK: Oynatmadan önce follower, kaydın ilk pozuna YAVAŞÇA (rampa) götürülür. Oynatma
sırasında her hedef limitlere ve LeRobot'un max_relative_target sınırına kırpılır.
Ctrl+C = acil durdurma (tork kapanır, kolu destekleyin).
"""

import argparse
import json
import time

import config
from so101.kinematik import TUM_MOTORLAR
from so101.robot import FollowerKol, HizSinirlayici, LeaderKol, durum_yazi


def kaydet(args):
    kareler = []
    follower = FollowerKol(sim=args.sim) if args.canli else None
    with LeaderKol(sim=args.sim) as leader:
        if follower:
            follower.baglan()
            follower.rampali_git(leader.oku(), hiz_deg_s=20)
        try:
            for i in (3, 2, 1):
                print(f"Kayıt {i} saniye sonra başlıyor...")
                time.sleep(1)
            print(f"KAYIT BAŞLADI ({args.sure} s). Leader kolu hareket ettirin. Ctrl+C ile erken bitirin.")
            hs = HizSinirlayici(args.hz)
            t0 = time.perf_counter()
            while time.perf_counter() - t0 < args.sure:
                d = leader.oku()
                kareler.append({"t": round(time.perf_counter() - t0, 4),
                                "konum": {k: round(v, 3) for k, v in d.items()}})
                if follower:
                    follower.gonder(d)
                if len(kareler) % int(args.hz) == 0:
                    print(f"  {kareler[-1]['t']:5.1f}s  {durum_yazi(d)}")
                hs.bekle()
        except KeyboardInterrupt:
            print("\nKayıt erken bitirildi.")
        finally:
            if follower:
                follower.guvenli_kapat(park=False)

    veri = {"hz": args.hz, "eklemler": TUM_MOTORLAR, "kareler": kareler}
    with open(args.dosya, "w", encoding="utf-8") as f:
        json.dump(veri, f, ensure_ascii=False, indent=1)
    print(f"{len(kareler)} kare kaydedildi -> {args.dosya}")


def oynat(args):
    with open(args.dosya, encoding="utf-8") as f:
        veri = json.load(f)
    kareler = veri["kareler"]
    if not kareler:
        raise RuntimeError("Kayıt boş.")
    print(f"{args.dosya}: {len(kareler)} kare, {kareler[-1]['t']:.1f} s, hız çarpanı {args.hiz_carpani}")

    gorsel = None
    if args.sim:
        from so101.gorsel import CubukGorsel
        gorsel = CubukGorsel(baslik="07 oynatma (sim)")

    with FollowerKol(sim=args.sim, gorsel=gorsel) as kol:
        print("İlk poza yavaşça gidiliyor...")
        kol.rampali_git(kareler[0]["konum"], hiz_deg_s=min(20.0, config.MAX_HIZ_DEG_S))
        for tekrar in range(args.tekrar):
            print(f"Oynatılıyor ({tekrar + 1}/{args.tekrar})...")
            if tekrar > 0:
                kol.rampali_git(kareler[0]["konum"], hiz_deg_s=min(20.0, config.MAX_HIZ_DEG_S))
            t0 = time.perf_counter()
            for kare in kareler:
                # Kaydın zaman damgasına göre bekle (hız çarpanı ile)
                hedef_zaman = t0 + kare["t"] / args.hiz_carpani
                bekle = hedef_zaman - time.perf_counter()
                if bekle > 0:
                    time.sleep(bekle)
                kol.gonder(kare["konum"])
        print("Oynatma bitti:", durum_yazi(kol.oku()))
        if gorsel and args.png:
            gorsel.guncelle_lerobot(kol.oku(), zorla=True)
            gorsel.kaydet(args.png)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mod", choices=["kaydet", "oynat"])
    ap.add_argument("--dosya", default=config.KAYIT_DOSYASI)
    ap.add_argument("--sure", type=float, default=10.0, help="kayıt süresi (s)")
    ap.add_argument("--hz", type=float, default=config.DONGU_HZ, help="kayıt frekansı")
    ap.add_argument("--canli", action="store_true", help="kayıt sırasında follower da hareket etsin")
    ap.add_argument("--hiz-carpani", type=float, default=1.0, help="oynatma hızı (0.5 = yarı hız)")
    ap.add_argument("--tekrar", type=int, default=1)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--png", default="")
    args = ap.parse_args()
    if not 0.1 <= args.hiz_carpani <= 2.0:
        raise RuntimeError("--hiz-carpani 0.1 ile 2.0 arasında olmalı.")
    kaydet(args) if args.mod == "kaydet" else oynat(args)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAcil durdurma (Ctrl+C).")
    except (RuntimeError, FileNotFoundError) as hata:
        print(f"\nHATA: {hata}")
