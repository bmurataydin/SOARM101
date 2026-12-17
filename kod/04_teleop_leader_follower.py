"""
04_teleop_leader_follower.py — Leader kolu elle hareket ettirin, follower aynısını yapsın.

Çalıştırma:
    python 04_teleop_leader_follower.py              # varsayılan 30 Hz
    python 04_teleop_leader_follower.py --hz 50
    python 04_teleop_leader_follower.py --sim        # robotsuz: sahte leader + 3B çizim
Durdurmak için: Ctrl+C  (follower torku kapanır -> kolu destekleyin!)

Ne yapar?
    1) İki kola bağlanır (leader torku LeRobot tarafından kapatılır, elle serbest hareket eder).
    2) Follower'ı, leader'ın o anki pozuna YAVAŞÇA (rampa) götürür — ani sıçramayı önler.
    3) Sabit frekansta döngü: leader oku -> limitlere kırp -> follower'a gönder.
       Her döngüde eklem başına en fazla config.MAX_RELATIVE_TARGET derece değişim (LeRobot sınırı).

Aynı işi LeRobot'un hazır komutu da yapar (README'ye bakın):
    lerobot-teleoperate --robot.type=so101_follower --robot.port=COM3 --robot.id=takipci_kol
                        --teleop.type=so101_leader --teleop.port=COM4 --teleop.id=lider_kol
"""

import argparse
import time

import config
from so101.robot import FollowerKol, HizSinirlayici, LeaderKol, durum_yazi


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hz", type=float, default=config.DONGU_HZ)
    ap.add_argument("--sim", action="store_true")
    ap.add_argument("--sure", type=float, default=0, help="saniye sonra dur (0 = sonsuz)")
    args = ap.parse_args()

    gorsel = None
    if args.sim:
        from so101.gorsel import CubukGorsel
        gorsel = CubukGorsel(baslik="04 teleop (sim)")

    with LeaderKol(sim=args.sim) as leader, FollowerKol(sim=args.sim, gorsel=gorsel) as follower:
        hedef = leader.oku()
        print("Follower leader'ın pozuna yavaşça getiriliyor...")
        follower.rampali_git(hedef, hiz_deg_s=min(20.0, config.MAX_HIZ_DEG_S))
        print(f"Teleoperasyon başladı ({args.hz:.0f} Hz). Ctrl+C ile çıkış.")

        hs = HizSinirlayici(args.hz)
        t0 = t_yaz = time.perf_counter()
        sayac = 0
        while True:
            hedef = leader.oku()
            gonderilen = follower.gonder(hedef)
            sayac += 1
            simdi = time.perf_counter()
            if simdi - t_yaz >= 1.0:  # saniyede bir durum yaz
                print(f"[{sayac / (simdi - t0):5.1f} Hz, gecikme={hs.gecikme_sayisi}] {durum_yazi(gonderilen)}")
                t_yaz = simdi
            if args.sure and simdi - t0 > args.sure:
                break
            hs.bekle()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nTeleoperasyon durduruldu (Ctrl+C).")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
