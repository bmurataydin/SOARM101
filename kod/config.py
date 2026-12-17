"""
config.py — Tüm ayarlar TEK YERDE. Scriptleri çalıştırmadan önce burayı düzenleyin.

Portları bulmak için:   python 01_port_bul.py
Bu dosya doğrudan çalıştırılmaz; diğer scriptler "import config" ile kullanır.
"""

# ---------------------------------------------------------------------------
# 1) Seri portlar (Windows'ta "COM3", "COM4" gibi; Linux'ta "/dev/ttyACM0")
#    Aygıt Yöneticisi > Bağlantı Noktaları (COM ve LPT) altında da görebilirsiniz.
# ---------------------------------------------------------------------------
FOLLOWER_PORT = "COM3"   # <-- DEĞİŞTİRİN: follower (12V adaptörlü, motorlu kol)
LEADER_PORT = "COM4"     # <-- DEĞİŞTİRİN: leader (5V adaptörlü, elle tutulan kol)

# ---------------------------------------------------------------------------
# 2) Robot kimlikleri (id). Kalibrasyon dosyası bu isimle saklanır:
#    %USERPROFILE%\.cache\huggingface\lerobot\calibration\robots\so_follower\<id>.json
#    %USERPROFILE%\.cache\huggingface\lerobot\calibration\teleoperators\so_leader\<id>.json
#    (Eski LeRobot sürümlerinde klasör adı so101_follower / so101_leader idi — DOĞRULA)
#    lerobot-calibrate komutunda kullandığınız id ile AYNI olmalı!
# ---------------------------------------------------------------------------
FOLLOWER_ID = "takipci_kol"
LEADER_ID = "lider_kol"

# LeRobot açı birimi: True -> kol eklemleri derece (0 = kalibrasyon aralığının ortası).
# Tutucu (gripper) her zaman 0..100 aralığındadır. Bu projedeki kinematik DERECE varsayar.
USE_DEGREES = True

# ---------------------------------------------------------------------------
# 3) Güvenlik / hız ayarları
# ---------------------------------------------------------------------------
# LeRobot'un kendi güvenlik sınırı: her send_action çağrısında hedef, mevcut konumdan
# en fazla bu kadar (derece) uzak olabilir. None = sınırsız. İlk denemelerde küçük tutun.
MAX_RELATIVE_TARGET = 10.0

# Bizim yazılım sınırımız: rampalı hareketlerde en yüksek eklem hızı (derece/saniye)
MAX_HIZ_DEG_S = 30.0          # ilk denemeler için yavaş; alıştıkça 60-90'a çıkarabilirsiniz
TUTUCU_MAX_HIZ = 50.0         # tutucu için birim/saniye (0..100 ölçeğinde)

# Kontrol döngüsü frekansı (Hz). STS3215 + USB için 30-60 Hz makul.
DONGU_HZ = 30

# Yazılım eklem limitleri (LeRobot birimleriyle). URDF limitlerinden biraz daha dar
# tutuldu. Kolunuzun gerçek kalibrasyonuna göre DOĞRULAYIN; tutucu 0..100.
EKLEM_LIMITLERI = {
    "shoulder_pan":  (-100.0, 100.0),
    "shoulder_lift": (-95.0, 95.0),
    "elbow_flex":    (-90.0, 90.0),
    "wrist_flex":    (-90.0, 90.0),
    "wrist_roll":    (-150.0, 150.0),
    "gripper":       (0.0, 100.0),
}

# Program biterken kolu önce bu poza (LeRobot birimleri) götürüp sonra torku kapatmak
# isterseniz doldurun; None ise doğrudan tork kapatılır (KOLU ELİNİZLE DESTEKLEYİN!).
# Örnek: {"shoulder_pan": 0, "shoulder_lift": -95, "elbow_flex": 90, "wrist_flex": 60,
#         "wrist_roll": 0, "gripper": 0}   # <- değerleri kendi kolunuzda DOĞRULAYIN
PARK_POZU = None

# ---------------------------------------------------------------------------
# 4) Dosyalar
# ---------------------------------------------------------------------------
KAYIT_DOSYASI = "kayit.json"   # 07_kayit_oynat.py varsayılan dosyası
