"""
03_tek_eklem_hareket.py — Tek bir eklemi yavaşça (rampalı) hedef açıya götürür,
isterseniz sonra başlangıç konumuna geri getirir.

Çalıştırma örnekleri:
    python 03_tek_eklem_hareket.py --eklem shoulder_pan --hedef 20
    python 03_tek_eklem_hareket.py --eklem elbow_flex --hedef 10 --hiz 15 --geri-don
    python 03_tek_eklem_hareket.py --eklem gripper --hedef 80
    python 03_tek_eklem_hareket.py --eklem shoulder_pan --hedef 30 --sim     # robotsuz

Eklem isimleri: shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll, gripper
Birimler: kol eklemleri derece, tutucu 0..100.

GÜVENLİK: İlk denemede küçük açı (ör. mevcut açı ±10°) ve düşük hız (--hiz 10) kullanın.
Hedef, config.EKLEM_LIMITLERI ile otomatik kırpılır. Ctrl+C = acil durdurma (tork kapanır,
kol düşer: elinizle destekleyin).
"""

import argparse

import config
from so101.kinematik import TUM_MOTORLAR
from so101.robot import FollowerKol, durum_yazi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--eklem", required=True, choices=TUM_MOTORLAR)
    ap.add_argument("--hedef", type=float, required=True, help="hedef açı (derece) / tutucu 0..100")
    ap.add_argument("--hiz", type=float, default=min(15.0, config.MAX_HIZ_DEG_S),
                    help="derece/saniye (varsayılan 15)")
    ap.add_argument("--geri-don", action="store_true", help="hedefe vardıktan sonra başlangıca dön")
    ap.add_argument("--sim", action="store_true", help="robot olmadan simülasyon (3B çizim)")
    args = ap.parse_args()

    gorsel = None
    if args.sim:
        from so101.gorsel import CubukGorsel
        gorsel = CubukGorsel(baslik="03 tek eklem (sim)")

    hiz = min(args.hiz, config.MAX_HIZ_DEG_S)
    with FollowerKol(sim=args.sim, gorsel=gorsel) as kol:
        bas = kol.oku()
        print("Başlangıç:", durum_yazi(bas))
        alt, ust = config.EKLEM_LIMITLERI[args.eklem]
        if not alt <= args.hedef <= ust:
            print(f"UYARI: hedef {args.hedef} limit dışında, [{alt}, {ust}] aralığına kırpılacak.")
        print(f"{args.eklem}: {bas[args.eklem]:.2f} -> {args.hedef:.2f}  (hız {hiz} °/s)")
        kol.rampali_git({args.eklem: args.hedef}, hiz_deg_s=hiz, yazdir=True)
        print("Vardı:", durum_yazi(kol.oku()))
        if args.geri_don:
            print("Başlangıca dönülüyor...")
            kol.rampali_git({args.eklem: bas[args.eklem]}, hiz_deg_s=hiz)
            print("Döndü:", durum_yazi(kol.oku()))
    if gorsel:
        gorsel.acik_tut()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAcil durdurma (Ctrl+C).")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
