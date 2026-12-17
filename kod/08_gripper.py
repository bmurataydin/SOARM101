"""
08_gripper.py — Tutucuyu (gripper) açar / kapatır ya da belirli bir değere getirir.

Çalıştırma:
    python 08_gripper.py ac            # tam aç (config'deki üst limit, 100)
    python 08_gripper.py kapa          # kapat (0)
    python 08_gripper.py 40            # %40 açıklık
    python 08_gripper.py dongu --tekrar 3   # aç-kapa 3 kez
    python 08_gripper.py ac --sim      # robotsuz

Birim: LeRobot'ta tutucu 0..100 aralığındadır (genelde 0 = kapalı, 100 = açık; kalibrasyona
bağlı — DOĞRULA: ilk denemede "40" gibi orta bir değerle başlayıp yönü görün).

GÜVENLİK / MOTOR SAĞLIĞI: Kapalı tutucuyla bir nesneyi uzun süre sıkmak motoru ısıtır.
LeRobot, follower tutucusu için akım/aşırı yük limitlerini zaten ayarlar; yine de nesne
tutarken tam 0 yerine nesneyi hafifçe sıkan bir değer (ör. 10-20) kullanın.
Parmaklarınızı tutucudan uzak tutun.
"""

import argparse
import time

import config
from so101.robot import FollowerKol, durum_yazi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("komut", help="ac | kapa | dongu | 0..100 arası sayı")
    ap.add_argument("--tekrar", type=int, default=2, help="dongu modunda tekrar sayısı")
    ap.add_argument("--hiz", type=float, default=config.TUTUCU_MAX_HIZ, help="birim/saniye")
    ap.add_argument("--sim", action="store_true")
    args = ap.parse_args()

    alt, ust = config.EKLEM_LIMITLERI["gripper"]
    config.TUTUCU_MAX_HIZ = min(args.hiz, 100.0)  # rampali_git tutucu hızını buradan okur

    with FollowerKol(sim=args.sim) as kol:
        print("Şu an:", durum_yazi(kol.oku()))
        if args.komut == "dongu":
            for i in range(args.tekrar):
                print(f"[{i + 1}/{args.tekrar}] aç"); kol.rampali_git({"gripper": ust}); time.sleep(0.5)
                print(f"[{i + 1}/{args.tekrar}] kapa"); kol.rampali_git({"gripper": alt}); time.sleep(0.5)
        else:
            hedef = {"ac": ust, "kapa": alt}.get(args.komut)
            if hedef is None:
                try:
                    hedef = float(args.komut)
                except ValueError:
                    raise RuntimeError("Komut 'ac', 'kapa', 'dongu' veya 0..100 arası bir sayı olmalı.")
            print(f"Tutucu -> {hedef}")
            kol.rampali_git({"gripper": hedef})
        print("Son:", durum_yazi(kol.oku()))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAcil durdurma (Ctrl+C).")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
