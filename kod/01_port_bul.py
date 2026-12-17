"""
01_port_bul.py — Bilgisayardaki seri portları (COM3, COM4 ...) listeler ve
hangi portun hangi kola ait olduğunu bulmanıza yardım eder.

Çalıştırma:
    python 01_port_bul.py          # sadece listele
    python 01_port_bul.py --bul    # USB kablosunu çıkarıp hangi portun kaybolduğunu bulur
                                   # (LeRobot'taki "lerobot-find-port" komutunun aynısı)

Gerekli: pyserial  (pip install pyserial)
Robot bağlı olmadan da çalışır (o zaman liste boş ya da başka cihazlar görünür).

Bulduğunuz portları config.py içindeki FOLLOWER_PORT / LEADER_PORT'a yazın.
İpucu: Waveshare/Feetech servo kartı genelde "USB-SERIAL CH340" veya
"USB Single Serial" (CH343) olarak görünür. Sürücü yüklü değilse WCH CH343 sürücüsünü kurun.
"""

import argparse

import so101  # noqa: F401  (Windows konsolunda UTF-8 çıktı için)

try:
    from serial.tools import list_ports
except ImportError:
    raise SystemExit("pyserial kurulu değil. Kurun:  python -m pip install pyserial")


def portlari_listele():
    portlar = sorted(list_ports.comports(), key=lambda p: p.device)
    if not portlar:
        print("Hiç seri port bulunamadı. Kolun USB kablosu ve GÜÇ adaptörü takılı mı?")
    for p in portlar:
        print(f"  {p.device:10s}  {p.description}  [VID:PID={p.vid}:{p.pid}]")
    return [p.device for p in portlar]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--bul", action="store_true", help="kablo çıkar/tak ile kolun portunu bul")
    args = ap.parse_args()

    print("Mevcut seri portlar:")
    once = portlari_listele()
    if not args.bul:
        return

    input("\nBulmak istediğiniz kolun USB kablosunu ÇIKARIN, sonra Enter'a basın...")
    sonra = [p.device for p in list_ports.comports()]
    kaybolan = [p for p in once if p not in sonra]
    if len(kaybolan) == 1:
        print(f"\nBu kolun portu: {kaybolan[0]}")
        print("USB kablosunu tekrar takın ve config.py'ye yazın.")
    elif not kaybolan:
        print("\nHiçbir port kaybolmadı. Doğru kabloyu mu çıkardınız?")
    else:
        print(f"\nBirden fazla port kayboldu: {kaybolan}")


if __name__ == "__main__":
    main()
