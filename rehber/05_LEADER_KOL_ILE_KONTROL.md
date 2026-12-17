# 05 — Leader (Kumanda) Kol ile Kontrol: Teleoperasyon

Hedef: Leader kolu elinizle hareket ettirdiğinizde follower kolun aynı hareketi yapması.

Ön koşul: İki kol da kalibre edildi ([04](04_KALIBRASYON_VE_MOTOR_ID.md)).

```
LEADER   = COM3, id = lider_kol    (5V)
FOLLOWER = COM4, id = takipci_kol  (12V)
```

---

## 1. Başlamadan önce güvenlik kontrolü (30 saniye)

1. **Leader'ı ve follower'ı benzer pozda tutun** (ikisi de dinlenme pozisyonunda). Program başladığı anda follower, leader'ın o anki pozuna **hızla** gider. İki kol çok farklı pozdaysa follower sert bir sıçrama yapar.
2. Follower'ın menzilinde (~40 cm yarıçap) **eşya, kablo, el, yüz olmasın**.
3. Adaptörler doğru: follower 12V, leader 5V.

---

## 2. Teleoperasyonu başlatma

PowerShell'de (satır sonundaki ters tırnak **`** işareti, komutun alt satırda devam ettiğini belirtir; ondan sonra boşluk **olmamalı**):

```powershell
conda activate lerobot

lerobot-teleoperate `
    --robot.type=so101_follower `
    --robot.port=COM4 `
    --robot.id=takipci_kol `
    --teleop.type=so101_leader `
    --teleop.port=COM3 `
    --teleop.id=lider_kol
```

Tek satır hali (kopyala-yapıştır için en güvenlisi):

```powershell
lerobot-teleoperate --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol
```

* Eğer bir kolun kalibrasyonu yoksa, program **önce kalibrasyonu başlatır**.
* Ekranda eklem değerlerinin aktığı bir tablo görürsünüz.
* **Durdurmak için:** `Ctrl + C`.

> ⚠️ **Durdurduğunuzda follower gevşer.** Varsayılan ayarda (`disable_torque_on_disconnect=True`) program kapanınca follower'ın torku kapanır ve kol yerçekimiyle **düşer**. `Ctrl+C`'den önce leader ile follower'ı masaya yakın dinlenme pozuna getirin veya follower'ı elinizle destekleyin.

---

## 3. Leader kolu nasıl kullanmalı? (İpuçları)

| İpucu | Neden |
|---|---|
| Kolu **tabanından değil, tutamaktan ve ön koldan** tutun | Hassas kontrol, follower'a aktarılan titreme azalır |
| **Yavaş ve akıcı** hareket edin | Follower 12V servolarla güçlü; ani hareket nesneleri fırlatabilir |
| Gripper'ı **tetikle** kontrol edin | Tetik sıkılınca follower'ın gripper'ı kapanır |
| Nesneyi kavrarken gripper'ı **sonuna kadar sıkmayın** | Follower gripper'ı yazılımda **%50 tork ve akım sınırı** ile korunuyor ama sürekli sıkıştırma servoyu ısıtır |
| Follower bir yere **takılırsa** leader'ı geri çekin | Follower hedefe ulaşamazsa servo zorlanır ve ısınır |
| Mekanik uçlara dayamayın | Kalibrasyondaki min/max aralıklarının dışına çıkılmaz ama uçlarda zorlama ısınma yapar |
| 10–15 dakikada bir mola | Servoların sıcaklığını düşürmek için (dokunduğunuzda çok sıcaksa dinlendirin) |

### İlk alıştırmalar

1. **Tek eklem**: Sadece `shoulder_pan`'ı çevirin; follower'ın aynı yöne döndüğünü doğrulayın. Sonra sırayla diğer eklemler.
2. **Ters hareket var mı?** Bir eklem ters yöne gidiyorsa → kalibrasyonu tekrarlayın.
3. **Kaydırma (offset) var mı?** Leader düzken follower eğikse → iki kolu da yeniden kalibre edin, orta pozu dikkatli verin.
4. **Basit görev**: Bir silgiyi/küpü alıp bir kaseye koyun.

---

## 4. Ayarlanabilir parametreler

| Parametre | Varsayılan | Açıklama |
|---|---|---|
| `--fps=30` | 60 | Döngü frekansı (saniyede kaç kez okunup gönderilir). Kayıtla aynı değeri kullanmak isteyebilirsiniz. |
| `--teleop_time_s=60` | (sınırsız) | Belirtilen saniye sonra otomatik durur |
| `--display_data=true` | false | **Rerun** penceresinde eklem açılarını (ve kameraları) canlı grafik olarak gösterir |
| `--robot.max_relative_target=10` | yok | Güvenlik: tek adımda bir eklemin gidebileceği en büyük açı farkını sınırlar (ani sıçramaları yumuşatır). Değeri küçültmek hareketi yavaşlatır. **Windows CLI'da sayı biçimi DOĞRULANMADI** |
| `--robot.disable_torque_on_disconnect=false` | true | Program kapanınca follower torku açık kalır (kol düşmez). **Dikkat:** servolar sürekli güç çeker ve ısınabilir; adaptörü çekene kadar kol kilitli kalır. |

Örnek: Rerun görselleştirmeli, 30 Hz:

```powershell
lerobot-teleoperate --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol --fps=30 --display_data=true
```

---

## 5. Kamerayla teleoperasyon

Önce kameraları bulun:

```powershell
lerobot-find-cameras opencv
```

Bu komut kameraları listeler ve her birinden test fotoğrafını `outputs\captured_images` klasörüne kaydeder. Fotoğraflara bakıp hangi numaranın (index) hangi kamera olduğunu belirleyin.

> Windows'ta dizüstü bilgisayarın kendi kamerası genelde **0** numaradır; USB kamera **1** olabilir.

Sonra (örnek: kitteki küçük kamera bileğe takılı = `wrist`, bir web kamerası yukarıdan bakıyor = `top`):

```powershell
lerobot-teleoperate `
    --robot.type=so101_follower `
    --robot.port=COM4 `
    --robot.id=takipci_kol `
    --robot.cameras="{ wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}, top: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}}" `
    --teleop.type=so101_leader `
    --teleop.port=COM3 `
    --teleop.id=lider_kol `
    --display_data=true
```

Kameraların yerleşimi ve ışık için: [07](07_YAPAY_ZEKA_VERI_KAYDI_VE_EGITIM.md).

---

## 6. Python ile teleoperasyon

LeRobot'un en sade örneği (kendi scriptimiz: [`../kod/04_teleop_leader_follower.py`](../kod/04_teleop_leader_follower.py)):

```python
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

robot = SO101Follower(SO101FollowerConfig(port="COM4", id="takipci_kol"))
leader = SO101Leader(SO101LeaderConfig(port="COM3", id="lider_kol"))
robot.connect()
leader.connect()

try:
    while True:
        action = leader.get_action()   # {'shoulder_pan.pos': ..., ...}
        robot.send_action(action)
finally:
    robot.disconnect()
    leader.disconnect()
```

---

## Kaynaklar

* LeRobot teleoperasyon (komut + Python API + kameralı sürüm): https://huggingface.co/docs/lerobot/il_robots
* `lerobot_teleoperate.py` (fps=60, teleop_time_s, display_data varsayılanları): https://github.com/huggingface/lerobot/blob/main/src/lerobot/scripts/lerobot_teleoperate.py
* SO follower yapılandırması (`disable_torque_on_disconnect`, `max_relative_target`): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/config_so_follower.py
* SO follower (gripper %50 tork/akım sınırı): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/so_follower.py
* Kameralar (`lerobot-find-cameras`): https://huggingface.co/docs/lerobot/cameras
* LeRobot komut özeti: https://huggingface.co/docs/lerobot/cheat-sheet
