# 04 — Motor ID Ayarı ve Kalibrasyon

Bu bölümde (1) motor ID'lerinin gerekip gerekmediğini, (2) her iki kolun kalibrasyonunu, (3) kalibrasyon dosyalarının nerede durduğunu öğreneceksiniz.

Varsayımlar (kendi değerlerinizle değiştirin):

```
LEADER   = COM3   →  id: lider_kol
FOLLOWER = COM4   →  id: takipci_kol
```

> **`id` nedir?** Kola verdiğiniz kalıcı bir isimdir. LeRobot kalibrasyon dosyasını bu isimle kaydeder ve sonraki tüm komutlarda (teleop, kayıt, çalıştırma) **aynı isimle** arar. Türkçe karakter ve boşluk kullanmayın.

---

## 1. Motor ID'leri: Assembled kitte gerekli mi?

**Kısa cevap: Hayır, assembled (montajlı) kitte genelde gerekmez.**

* Seeed'in SO-101 wiki ve kurs sayfaları: "Montajlı SO-ARM101 kullanıyorsanız motor montajı/ayarı bölümünü atlayın, doğrudan kalibrasyona geçin."
* Yani ID'ler (1…6) ve baud hızı (1 Mbps) fabrikada yazılmış olarak gelir. Seeed bunu "fabrikada yazıldı" diye açıkça belgeleyen tek bir resmi cümleyi ürün sayfasında vermiyor; **kitinize özel kesinlik: KISMEN DOĞRULANDI**.
* **Ne zaman ID ayarı yapmalısınız?**
  * Kalibrasyonda `Motor 'xxx' was not found` / `Missing motor IDs` gibi hatalar kablo ve güç kontrolüne rağmen sürüyorsa,
  * Bir servoyu yenisiyle **değiştirdiyseniz** (yeni servolar ID=1 ile gelir),
  * Başka robottan motor taşıdıysanız.

### ID ayarı nasıl yapılır? (`lerobot-setup-motors`)

> ⚠️ Bu işlem motorlara **tek tek** bağlanmayı gerektirir: zincirdeki 3 pinli kabloları sökmeniz gerekir. Montajlı kolda bu, kabloların gövdeden çıkarılması demektir. Sadece gerçekten gerekiyorsa yapın; çoğu zaman yalnızca **değiştirdiğiniz tek motor** için yapılır.

Follower için:

```powershell
lerobot-setup-motors --robot.type=so101_follower --robot.port=COM4
```

Leader için:

```powershell
lerobot-setup-motors --teleop.type=so101_leader --teleop.port=COM3
```

Program sırayla şunu ister (sondan başa doğru, gripper'dan başlayarak):

```
Connect the controller board to the 'gripper' motor only and press enter.
'gripper' motor id set to 6
Connect the controller board to the 'wrist_roll' motor only and press enter.
...
```

Her seferinde **yalnızca istenen motor** karta bağlı olmalı (motorun diğer zincir bağlantısı da sökülü). Her Enter'dan önce güç ve USB kablosunu kontrol edin. Bittiğinde zinciri tekrar kurun: kart → ID1 → ID2 → … → ID6.

---

## 2. Kalibrasyon nedir, neden şart?

Her servo 0–4095 arası ham bir değer okur; ama "kolun ortası" farklı kollarda farklı ham değerlere denk gelir. Kalibrasyon:

1. Her eklemin **orta noktasını** (homing offset) belirler,
2. Her eklemin **iki mekanik uç noktasını** (min/max aralık) kaydeder.

Böylece leader ve follower **aynı fiziksel pozda aynı açı değerlerini** verir. Bu, teleoperasyonun doğru çalışması ve eğitilen bir yapay zeka modelinin başka bir SO-101'de de çalışabilmesi için kritiktir.

> Assembled kitte de kalibrasyon **zorunludur**.

---

## 3. Follower kalibrasyonu (12V adaptör takılı!)

```powershell
conda activate lerobot
lerobot-calibrate --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol
```

Adımlar:

1. Program motorların **torkunu kapatır** — kol elle serbestçe hareket eder. Kolu destekleyin, düşmesin.
2. Ekranda: `Move the joints to the middle of their range of motion and press ENTER....`
   → Tüm eklemleri **hareket aralıklarının ortasına** getirin (aşağıdaki "orta poz" tarifine bakın) ve **Enter**'a basın.
3. Ekranda: `Move ... sequentially through their entire ranges of motion.` ve `Recording positions. Press ENTER to stop...`
   → **Her eklemi tek tek**, bir uç noktadan diğer uç noktaya **yavaşça ve tamamen** götürün (mekanik durma noktasına kadar, zorlamadan). Ekrandaki tablo MIN/POS/MAX değerlerinin güncellendiğini görürsünüz.
4. Tüm eklemler bitince **Enter**. Kalibrasyon dosyası kaydedilir.

### "Orta poz" nasıl görünür?

```
   Yandan bakış — yaklaşık "L" / "Γ" şekli
              ┌──●──[gripper]     wrist_flex: düz (ön kolla aynı hizada)
              │                   wrist_roll: gripper çenesi yukarı/aşağı simetrik
   elbow ●────┘  ← dirsek ~90°    gripper: yarı açık
         │
         │      ← üst kol dik / hafif öne
 shoulder●      shoulder_pan: kol tam karşıya (ortada) bakıyor
     ┌───┴───┐
     │ TABAN │
```

LeRobot'un kalibrasyon videosu: https://huggingface.co/docs/lerobot/so101#calibration-video — ilk seferde mutlaka izleyin.

### Uç noktaları kaydetme sırası (öneri)

| Sıra | Eklem | Ne yapın |
|---|---|---|
| 1 | `shoulder_pan` | Kolu en sağa, sonra en sola döndürün |
| 2 | `shoulder_lift` | Kolu en öne/aşağıya, sonra en arkaya |
| 3 | `elbow_flex` | Dirseği tam açın, sonra tam bükün |
| 4 | `wrist_flex` | Bileği tam yukarı, sonra tam aşağı |
| 5 | `wrist_roll` | **Bu eklem tam tur dönebilir; LeRobot aralığını kaydetmez** (kodda "full turn motor"). Hafifçe çevirmeniz yeterli. |
| 6 | `gripper` | Tam açın, sonra tam kapatın |

> Seeed notu: Bazı LeRobot sürümlerinde kalibrasyon sırasında 5 numaralı servonun (wrist_roll) değeri değişmiyor görünebilir; bu normaldir.

---

## 4. Leader kalibrasyonu (5V adaptör takılı!)

```powershell
lerobot-calibrate --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol
```

Adımlar follower ile **aynıdır**: orta poz → Enter → her eklemi uçtan uca → Enter.
Gripper için tutamaktaki **tetiği** tamamen bırakın ve tamamen sıkın.

---

## 5. Kalibrasyon dosyaları nerede?

LeRobot dosyaları `HF_LEROBOT_CALIBRATION` klasörüne yazar. Windows'ta varsayılan:

```
C:\Users\<KULLANICI>\.cache\huggingface\lerobot\calibration\
├── robots\
│   └── so_follower\        (eski sürümlerde: so101_follower\)
│       └── takipci_kol.json
└── teleoperators\
    └── so_leader\          (eski sürümlerde: so101_leader\)
        └── lider_kol.json
```

PowerShell'de görmek için:

```powershell
Get-ChildItem -Recurse "$HOME\.cache\huggingface\lerobot\calibration"
Get-Content "$HOME\.cache\huggingface\lerobot\calibration\robots\so_follower\takipci_kol.json"
```

Her motor için `id`, `drive_mode`, `homing_offset`, `range_min`, `range_max` alanlarını görürsünüz.

**Yedek alın:** İyi bir kalibrasyondan sonra bu `.json` dosyalarını proje klasörünüze kopyalayın.

```powershell
Copy-Item -Recurse "$HOME\.cache\huggingface\lerobot\calibration" "$HOME\Desktop\SO-ARM101\kalibrasyon_yedek"
```

> Farklı bir klasör kullanmak isterseniz `HF_LEROBOT_CALIBRATION` ortam değişkenini ayarlayabilirsiniz (ör. `$env:HF_LEROBOT_CALIBRATION = "D:\robot\kalibrasyon"`).

---

## 6. Yeniden kalibrasyon

* Aynı `id` ile `lerobot-calibrate` tekrar çalıştırıldığında, mevcut dosya varsa program onu kullanmak isteyip istemediğinizi sorar; Seeed'e göre yeniden kalibrasyon için istemde **`c`** yazıp Enter'a basabilirsiniz.
* Ya da ilgili `.json` dosyasını silip (veya başka adla yedekleyip) komutu tekrar çalıştırın.
* Kalibrasyonu **yeniden** yapmanız gereken durumlar: kol tamir edildi/servo değişti, follower leader'ı ters/kaymış takip ediyor, `Magnitude ... exceeds 2047` hatası (önce kolu kapatıp açın, sonra yeniden kalibre edin).

---

## 7. Python ile kalibrasyon (isteğe bağlı)

```python
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

config = SO101FollowerConfig(port="COM4", id="takipci_kol")
follower = SO101Follower(config)
follower.connect(calibrate=False)
follower.calibrate()
follower.disconnect()
```

Sonraki adım: [05 — Leader Kol ile Kontrol](05_LEADER_KOL_ILE_KONTROL.md)

---

## Kaynaklar

* LeRobot SO-101 (setup-motors, calibrate, Python API): https://huggingface.co/docs/lerobot/so101
* LeRobot `motors_bus.py` (kalibrasyon istem metinleri): https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/motors_bus.py
* LeRobot `so_follower.py` (`full_turn_motors=["wrist_roll"]`): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/so_follower.py
* LeRobot `constants.py` (kalibrasyon klasörü): https://github.com/huggingface/lerobot/blob/main/src/lerobot/utils/constants.py
* Seeed wiki (montajlı kolda kalibrasyona geç, `c` ile yeniden kalibrasyon, servo 5 notu): https://wiki.seeedstudio.com/lerobot_so100m_new/
* Seeed kurs bölüm 6 (montajlı kol → bölüm 10'a geç): https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
* Seeed kurs bölüm 10 (kalibrasyon): https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_10/
* **DOĞRULANMADI:** Assembled kitte ID'lerin fabrikada yazıldığına dair Seeed ürün sayfasında açık ifade yok (wiki "atla" diyor); mevcut dosya varken çıkan istemin tam metni sürüme göre değişebilir.
