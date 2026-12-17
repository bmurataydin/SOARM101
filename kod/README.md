# SO-ARM101 (Seeed Studio, assembled kit Pro) — Python örnek kodları

Bu klasör, SO-101 **leader** (elle tutulan) ve **follower** (motorlu) kolları Windows 11
üzerinde Python ile kullanmak için sade, bol açıklamalı örnekler içerir. Robot işlerini
Hugging Face **LeRobot** kütüphanesi yapar; burada onun üstüne ince bir güvenlik katmanı,
URDF tabanlı kinematik ve robotsuz çalışan bir simülasyon/görselleştirme modu var.

> Not: Kodlar LeRobot'un 2026 sonundaki `main` dalına (paket sürümü 0.7.x) göre yazıldı.
> Emin olunamayan yerler kodda **DOĞRULA** notuyla işaretlidir.

---

## 1. Kurulum

### 1.1 Python sürümü
LeRobot **Python ≥ 3.12** ister; resmi önerilen sürüm **3.12**. Bilgisayarınızdaki
Python 3.13 robotsuz kısımlar (kinematik, `--sim`) için sorunsuz çalışır; gerçek robot
için ayrı bir 3.12 ortamı kurmanız önerilir.

### 1.2 Ortam (conda önerilir — Miniforge)
```powershell
# Miniforge kurulu olduğunu varsayıyoruz: https://conda-forge.org/download/
conda create -y -n lerobot python=3.12
conda activate lerobot
pip install "lerobot[feetech]"          # LeRobot + Feetech (STS3215) servo desteği
cd C:\Users\cybb\Desktop\SO-ARM101\kod
python -m pip install -r requirements.txt
```

### 1.2' (alternatif) venv
```powershell
py -3.12 -m venv .venv
.venv\Scripts\activate
pip install "lerobot[feetech]"
python -m pip install -r requirements.txt
```

Sadece robotsuz denemek isterseniz LeRobot gerekmez:
`python -m pip install numpy matplotlib pyserial`

### 1.3 Donanım hazırlığı (Pro kit)
* **Güç:** Pro kitte **follower 12V**, **leader 5V** adaptör kullanır. Adaptörleri
  KARIŞTIRMAYIN (yanlış voltaj motorlara zarar verebilir). USB motorlara güç vermez;
  her kolda hem USB hem güç adaptörü takılı olmalı.
* Waveshare servo kartı kullanılıyorsa iki jumper **B** (USB) kanalında olmalı.
* Windows sürücüsü: kart Aygıt Yöneticisinde COM portu olarak görünmüyorsa WCH CH340/CH343
  sürücüsünü kurun.
* Kolları masaya sağlam sabitleyin (kelepçe).

### 1.4 LeRobot ile ilk ayarlar (bir kez yapılır)
Assembled kitte motor ID'leri genelde fabrikada ayarlıdır; `lerobot-setup-motors` adımını
ancak motorlar tanınmazsa yapın.
```powershell
lerobot-find-port                         # her kol için: USB'yi çıkar -> Enter -> port adı
# (veya: python 01_port_bul.py --bul)

# Sadece gerekirse (motor ID / baudrate ayarı, her motoru tek tek takarak):
lerobot-setup-motors --robot.type=so101_follower --robot.port=COM3
lerobot-setup-motors --teleop.type=so101_leader --teleop.port=COM4

# KALİBRASYON (zorunlu): kolu tüm eklemler aralığın ortasındayken tut, Enter,
# sonra her eklemi tam aralığı boyunca gezdir, Enter.
lerobot-calibrate --robot.type=so101_follower --robot.port=COM3 --robot.id=takipci_kol
lerobot-calibrate --teleop.type=so101_leader --teleop.port=COM4 --teleop.id=lider_kol

# Hazır teleoperasyon (kontrol amaçlı)
lerobot-teleoperate --robot.type=so101_follower --robot.port=COM3 --robot.id=takipci_kol --teleop.type=so101_leader --teleop.port=COM4 --teleop.id=lider_kol
```
Kalibrasyon dosyaları (id ile adlandırılır, **id'ler config.py ile aynı olmalı**):
```
%USERPROFILE%\.cache\huggingface\lerobot\calibration\robots\so_follower\takipci_kol.json
%USERPROFILE%\.cache\huggingface\lerobot\calibration\teleoperators\so_leader\lider_kol.json
```
(`HF_LEROBOT_CALIBRATION` ortam değişkeniyle değiştirilebilir. Eski LeRobot sürümlerinde
klasör adları `so101_follower` / `so101_leader` idi — DOĞRULA. Yeniden kalibrasyon için
dosyayı silin.)

---

## 2. Dosyalar

| Dosya | Ne yapar | Robot gerekli mi? |
|---|---|---|
| `config.py` | Port, id, hız, eklem limitleri, park pozu — **tüm ayarlar burada** | — |
| `so101/kinematik.py` | URDF'den ileri kinematik, Jacobian, DLS ters kinematik, LeRobot↔model açı dönüşümü. `python -m so101.kinematik` ile kendini test eder | Hayır |
| `so101/robot.py` | LeRobot sınıflarını saran katman: `FollowerKol`, `LeaderKol` (baglan/oku/gonder/rampali_git/guvenli_kapat), limit ve hız kırpma, `--sim` için sahte kol | — |
| `so101/gorsel.py` | matplotlib 3B çubuk model. `python -m so101.gorsel` = kaydırıcılı oyuncak | Hayır |
| `so101/so101.urdf` | SO101 URDF (kaynak aşağıda) | — |
| `01_port_bul.py` | Seri portları listeler, `--bul` ile hangi kol hangi port | Hayır |
| `02_eklemleri_oku.py` | Açıları sürekli yazdırır (hareket ettirmez) | `--sim` ile hayır |
| `03_tek_eklem_hareket.py` | Tek eklemi rampalı, yavaşça hedefe götürür | `--sim` ile hayır |
| `04_teleop_leader_follower.py` | Leader → follower, sabit Hz döngü, temiz çıkış | `--sim` ile hayır |
| `05_ileri_kinematik_canli.py` | Canlı açılardan uç konumu (x,y,z) ve yönelim | `--sim` ile hayır |
| `06_kartezyen_hareket.py` | IK ile x,y,z hedefe düz çizgide gider (önce tüm yolu planlar) | `--sim` ile hayır |
| `07_kayit_oynat.py` | Leader ile kaydet (JSON) → follower ile oynat | `--sim` ile hayır |
| `08_gripper.py` | Tutucuyu aç/kapa/yüzde | `--sim` ile hayır |

Bütün scriptler `kod\` klasöründen çalıştırılır ve `--help` ile kullanım gösterir.

---

## 3. Önerilen çalıştırma sırası

**Robotsuz (hemen deneyebilirsiniz):**
```powershell
python -m so101.kinematik                       # kinematik self-test
python -m so101.gorsel                          # kaydırıcılarla kolu oynat
python 05_ileri_kinematik_canli.py --sim
python 06_kartezyen_hareket.py --sim --x 250 --y 100 --z 120 --geri-don
python 07_kayit_oynat.py kaydet --sim --sure 5 ; python 07_kayit_oynat.py oynat --sim
```

**Gerçek robot (sırayla, her adımda emin olun):**
1. `python 01_port_bul.py --bul` → portları `config.py`'ye yazın.
2. `lerobot-calibrate` (yukarıda) — iki kol için.
3. `python 02_eklemleri_oku.py --leader` → leader'ı elle oynatın, açıların değiştiğini görün.
4. `python 02_eklemleri_oku.py` → follower okunuyor mu? (hareket yok)
5. `python 05_ileri_kinematik_canli.py --leader --ciz` → kinematik model gerçek kolla aynı
   yöne mi dönüyor? (bkz. "Açı konvansiyonu")
6. `python 08_gripper.py 40` → ilk küçük hareket.
7. `python 03_tek_eklem_hareket.py --eklem shoulder_pan --hedef 10 --hiz 10 --geri-don`
8. `python 04_teleop_leader_follower.py`
9. `python 07_kayit_oynat.py kaydet --sure 10` → `python 07_kayit_oynat.py oynat --hiz-carpani 0.5`
10. `python 06_kartezyen_hareket.py --sim ...` ile planı görün, sonra gerçek robotta küçük
    göreceli hareket: `python 06_kartezyen_hareket.py --goreceli --z 20 --hiz 10`

---

## 4. GÜVENLİK

* **İlk denemelerde düşük hız:** `config.MAX_HIZ_DEG_S = 30` (rampalar), `MAX_RELATIVE_TARGET = 10`
  (LeRobot'un tek komutta izin verdiği en büyük adım). Alıştıkça artırın.
* **Kolu destekleyin:** Program bittiğinde ya da **Ctrl+C** ile durdurulduğunda follower'ın
  **torku kapatılır** — kol kendi ağırlığıyla düşer. Ctrl+C'ye basmadan önce/basarken kolu
  bir elinizle tutun. (`config.PARK_POZU` tanımlarsanız normal çıkışta önce oraya yavaşça gider.)
* **Acil durdurma = Ctrl+C:** Döngü durur, park edilmeden hemen tork kapatılır ve bağlantı
  kesilir. Program yanıt vermiyorsa **follower'ın 12V güç fişini çekin.**
* Çalışma alanında (≈1 m) insan, kablo, değerli eşya olmasın; kol masaya sabit olsun.
* Kablo takıp çıkarmadan önce gücü kesin.
* Anormal ses, titreme, ısınma görürseniz hemen durdurun. Tutucuyla bir nesneyi uzun süre
  tam güçle sıkmayın (motor ısınır).
* Teleop/oynatma başlarken follower önce leader'ın/kaydın ilk pozuna **yavaşça** götürülür;
  yine de ilk seferde kolu izleyin.
* Kartezyen harekette tüm yol önce planlanır; erişilemeyen hedefte robot hiç kıpırdamaz.
  `--min-z` (varsayılan 20 mm) altındaki hedefler reddedilir — ancak model kalibrasyonla
  birkaç derece/mm sapabilir, masaya yakın çalışırken dikkatli olun.

---

## 5. Kinematik: açı konvansiyonu

* **URDF kaynağı:** [TheRobotStudio/SO-ARM100 — Simulation/SO101/so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf)
  (`so101/so101.urdf` olarak kopyalandı). Zincir: `base_link → shoulder_pan → shoulder_lift →
  elbow_flex → wrist_flex → wrist_roll → gripper_frame_link` (uç noktası; LeRobot'un
  `RobotKinematics` varsayılanıyla aynı).
* **"new_calib" konvansiyonu:** her eklemin 0'ı eklem aralığının ortası. LeRobot da
  `use_degrees=True` iken `derece = (ham - (min+max)/2) * 360/4095` hesaplar, yani 0 =
  kalibrasyonda gezdirdiğiniz aralığın ortası. Bu nedenle dönüşüm:
  `q_rad = YON * radians(derece - OFSET_DEG)` — varsayılan `YON=+1`, `OFSET_DEG=0`
  (LeRobot'un kendi kinematik modülü de böyle yapar).
* **Sıfır pozu:** üst kol dik yukarı, ön kol ve bilek yatay ileri; uç ≈ (391, 0, 227) mm.
* **Pozitif yönler (modelde):** pan+ → uç sağa (-y), lift+ → öne/aşağı, elbow+ → aşağı,
  wrist_flex+ → aşağı.
* **DOĞRULA:** kalibrasyonda eklemleri tam uçlara götürmediyseniz "orta" kayar (birkaç derece
  ofset); bir eklemin dönüş yönü ters çıkabilir. `05_ileri_kinematik_canli.py --leader --ciz`
  ile kontrol edip `so101/kinematik.py` içindeki `YON` / `OFSET_DEG` sözlüklerini düzeltin.
* Tutucu: LeRobot 0..100 ↔ URDF -10°..+100°, doğrusal yaklaşım (kinematik zincire dahil değil).
* Kol 5 serbestlik derecelidir; IK varsayılan olarak sadece **konumu** (x,y,z) hedefler,
  `wrist_roll` sabit tutulur. İsteğe bağlı yönelim hedefi `ik(..., hedef_R=...)` ile verilebilir.

---

## 6. Kaynaklar
* LeRobot SO-101 belgesi: https://huggingface.co/docs/lerobot/so101
* LeRobot kurulum: https://huggingface.co/docs/lerobot/installation
* LeRobot kaynak: https://github.com/huggingface/lerobot (`src/lerobot/robots/so_follower`,
  `src/lerobot/teleoperators/so_leader`, `src/lerobot/motors/motors_bus.py`, `src/lerobot/model/kinematics.py`)
* Seeed wiki: https://wiki.seeedstudio.com/lerobot_so100m_new/
* URDF: https://github.com/TheRobotStudio/SO-ARM100/tree/main/Simulation/SO101
