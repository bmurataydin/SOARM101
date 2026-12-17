"""
06_kartezyen_hareket.py — Uç efektörü (tutucu ucunu) x, y, z hedefine DÜZ ÇİZGİ boyunca götürür.
Ters kinematik (IK) ile her ara nokta için eklem açıları hesaplanır.

Çalıştırma (birimler milimetre, base_link çerçevesi: x ileri, y sol, z yukarı):
    python 06_kartezyen_hareket.py --sim                              # robotsuz, varsayılan hedef
    python 06_kartezyen_hareket.py --sim --x 250 --y 100 --z 120
    python 06_kartezyen_hareket.py --x 300 --y 0 --z 200 --hiz 20     # GERÇEK robot
    python 06_kartezyen_hareket.py --goreceli --x 0 --y 0 --z -30      # şu anki konumdan 3 cm aşağı
    python 06_kartezyen_hareket.py ... --geri-don                       # sonra başlangıca dön

Nasıl çalışır?
    1) Mevcut eklem açıları okunur, ileri kinematikle uç konumu p0 bulunur.
    2) p0 -> hedef düz çizgisi, yumuşak hız profiliyle (başta/sonda yavaş) ara noktalara bölünür.
    3) HAREKETTEN ÖNCE tüm ara noktalar için IK çözülür (bir öncekinden başlayarak).
       Herhangi bir nokta erişilemezse veya eklemlerde sıçrama varsa robot HİÇ hareket etmez.
    4) Açılar sabit frekansta gönderilir. Bilek dönüşü (wrist_roll) ve tutucu sabit tutulur.

GÜVENLİK: İlk denemede --sim ile planı görün, sonra gerçek robotta küçük, göreceli hareketlerle
(--goreceli, birkaç cm) ve düşük hızla (--hiz 10) başlayın. Masaya çarpmayı önlemek için
z < --min-z olan hedefler reddedilir. Kinematik modelin gerçek kolla uyumunu önce
05_ileri_kinematik_canli.py ile kontrol edin (YON/OFSET, bkz. so101/kinematik.py).
"""

import argparse
import math

import numpy as np

import config
from so101.kinematik import SO101Kinematik, lerobot_to_model, model_to_lerobot
from so101.robot import FollowerKol, HizSinirlayici, yumusak


def yol_planla(kin, q0, p_hedef, hiz_mm_s, hz, maks_eklem_sicrama_deg=8.0):
    """Düz çizgi yolu için eklem açıları listesi döndürür. Hata varsa RuntimeError."""
    p0 = kin.konum(q0)
    mesafe = float(np.linalg.norm(p_hedef - p0))
    sure = max(mesafe * 1000 / hiz_mm_s, 0.5)
    n = max(2, int(math.ceil(sure * hz)))
    noktalar, qlar = [], []
    q = q0.copy()
    for i in range(1, n + 1):
        p = p0 + (p_hedef - p0) * yumusak(i / n)
        q_yeni, ok, hata = kin.ik(p, q, deneme=1 if i > 1 else 8)
        if not ok:
            raise RuntimeError(f"IK çözülemedi: ara nokta {i}/{n} {np.round(p * 1000, 1)} mm, "
                               f"kalan hata {hata * 1000:.1f} mm (erişim dışı veya eklem limiti)")
        sicrama = np.degrees(np.abs(q_yeni - q)).max()
        if sicrama > maks_eklem_sicrama_deg:
            raise RuntimeError(f"Ara nokta {i}/{n}'de eklemlerde {sicrama:.1f}° sıçrama var "
                               f"(tekillik/limit yakını). Başka bir hedef deneyin.")
        noktalar.append(p)
        qlar.append(q_yeni)
        q = q_yeni
    return np.array(noktalar), qlar, mesafe, sure


def git(kol, kin, p_hedef, args, gorsel=None):
    d = kol.oku()
    q0 = lerobot_to_model(d)
    p0 = kin.konum(q0)
    print(f"Başlangıç uç konumu: {np.round(p0 * 1000, 1)} mm")
    print(f"Hedef               : {np.round(p_hedef * 1000, 1)} mm")
    noktalar, qlar, mesafe, sure = yol_planla(kin, q0, p_hedef, args.hiz, args.hz)
    print(f"Plan hazır: {mesafe * 1000:.1f} mm, {len(qlar)} ara nokta, ~{sure:.1f} s")
    if gorsel:
        gorsel.hedef_ayarla(p_hedef, np.vstack([p0, noktalar]))

    hs = HizSinirlayici(args.hz)
    for q in qlar:
        hedef = model_to_lerobot(q)
        hedef = {k[:-4]: v for k, v in hedef.items()}
        hedef["wrist_roll"] = d["wrist_roll"]  # IK bilek dönüşünü değiştirmez
        kol.gonder(hedef)
        hs.bekle()
    son = kin.konum(lerobot_to_model(kol.oku()))
    print(f"Varılan uç konumu  : {np.round(son * 1000, 1)} mm "
          f"(hata {np.linalg.norm(son - p_hedef) * 1000:.1f} mm)")
    if gorsel:
        gorsel.guncelle(lerobot_to_model(kol.oku()), zorla=True)
    return p0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--x", type=float, default=None, help="mm")
    ap.add_argument("--y", type=float, default=None, help="mm")
    ap.add_argument("--z", type=float, default=None, help="mm")
    ap.add_argument("--goreceli", action="store_true", help="x,y,z mevcut konuma eklenir")
    ap.add_argument("--hiz", type=float, default=20.0, help="uç hızı mm/s (varsayılan 20)")
    ap.add_argument("--hz", type=float, default=config.DONGU_HZ)
    ap.add_argument("--min-z", type=float, default=20.0, help="izin verilen en düşük z (mm)")
    ap.add_argument("--geri-don", action="store_true")
    ap.add_argument("--sim", action="store_true", help="robot olmadan simülasyon + 3B çizim")
    ap.add_argument("--png", default="", help="sonda çizimi PNG olarak kaydet")
    args = ap.parse_args()

    kin = SO101Kinematik()
    gorsel = None
    if args.sim:
        from so101.gorsel import CubukGorsel
        gorsel = CubukGorsel(kin, baslik="06 kartezyen hareket (sim)")

    with FollowerKol(sim=args.sim, gorsel=gorsel) as kol:
        if args.sim:
            # Sahte kolu daha gerçekçi bir başlangıç pozuna koy (anlık)
            kol.robot.send_action({"shoulder_lift.pos": -30.0, "elbow_flex.pos": 40.0, "wrist_flex.pos": 50.0})
            kol._son_hedef = kol.oku()
        p_simdi = kin.konum(lerobot_to_model(kol.oku())) * 1000
        if args.goreceli:
            hedef_mm = p_simdi + np.array([args.x or 0.0, args.y or 0.0, args.z or 0.0])
        else:
            varsayilan = [250.0, 100.0, 120.0] if args.sim else list(p_simdi)
            hedef_mm = np.array([v if v is not None else dv
                                 for v, dv in zip((args.x, args.y, args.z), varsayilan)])
        if hedef_mm[2] < args.min_z:
            raise RuntimeError(f"Hedef z={hedef_mm[2]:.0f} mm, --min-z={args.min_z} altında. Reddedildi.")
        p0 = git(kol, kin, hedef_mm / 1000.0, args, gorsel)
        if args.geri_don:
            print("\nBaşlangıca dönülüyor...")
            git(kol, kin, p0, args, gorsel)
        if gorsel and args.png:
            gorsel.kaydet(args.png)
    if gorsel:
        gorsel.acik_tut()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAcil durdurma (Ctrl+C).")
    except RuntimeError as hata:
        print(f"\nHATA: {hata}")
