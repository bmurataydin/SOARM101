# 00 — BAŞLA BURADAN: SO-ARM101 Pro Kit Rehberi

> Bu rehber, Seeed Studio **SO-ARM101 Low Cost AI Arm — Assembled Kit Pro** setini ilk kez kullanacak biri için yazıldı.
> İşletim sistemi: **Windows 11**. Komutlar **PowerShell** için verilmiştir.
> Robot bilgisi gerekmez; her terimi [SOZLUK.md](SOZLUK.md) dosyasında bulabilirsiniz.

---

## 1. Bu set nedir? (Tek paragrafta)

Elinizde **iki adet 6 eksenli küçük robot kol** var:

* **Leader kol (kumanda / "lider")**: Siz elinizle tutup hareket ettirirsiniz. Motorları sadece **açı ölçer** (sensör gibi çalışır), kendisi güç uygulamaz.
* **Follower kol (robot / "takipçi")**: Asıl robot budur. Leader kolun açılarını bilgisayar üzerinden okur ve **aynısını taklit eder**.

Bu "ustayı taklit eden çırak" düzenine **teleoperasyon** denir. Teleoperasyon sırasında kamera görüntüsü ve eklem açıları kaydedilirse, bu kayıtlardan bir **yapay zeka politikası** (ör. ACT, SmolVLA) eğitilir; sonra follower kol görevi **kendi başına** yapar. Yazılım tarafında Hugging Face'in açık kaynak **LeRobot** kütüphanesi kullanılır.

```
   SİZİN ELİNİZ                BİLGİSAYAR (Windows 11)            ROBOT
 ┌──────────────┐  USB-C   ┌─────────────────────────────┐ USB-C ┌──────────────┐
 │  LEADER KOL  │ ───────► │ LeRobot (Python)            │ ────► │ FOLLOWER KOL │
 │ (5V adaptör) │  açılar  │ leader açısı → follower'a   │ komut │ (12V adaptör)│
 └──────────────┘          │ + kamera + kayıt + yapay zeka│       └──────────────┘
                           └─────────────────────────────┘
```

---

## 2. Klasör yapısı haritası

```
SO-ARM101\
├── rehber\                      ← ŞU AN BURADASINIZ (adım adım Türkçe rehber)
│   ├── 00_BASLA_BURADAN.md          Genel bakış + yol haritası
│   ├── 01_DONANIM_TANITIMI.md       Parçalar, eklemler, servolar, leader/follower
│   ├── 02_BILGISAYARA_BAGLAMA.md    Kablo, güç adaptörü, sürücü, COM port
│   ├── 03_YAZILIM_KURULUMU.md       Miniforge/Miniconda + LeRobot kurulumu
│   ├── 04_KALIBRASYON_VE_MOTOR_ID.md Motor ID ve kalibrasyon
│   ├── 05_LEADER_KOL_ILE_KONTROL.md Teleoperasyon (kumanda ile sürme)
│   ├── 06_KOMUTLAR_REFERANSI.md     Tüm komutlar tek tabloda
│   ├── 07_YAPAY_ZEKA_VERI_KAYDI_VE_EGITIM.md  Kamera, kayıt, eğitim, çalıştırma
│   ├── 08_SORUN_GIDERME_VE_GUVENLIK.md
│   └── SOZLUK.md                    Terimler sözlüğü
├── kod\                         ← Python örnek scriptleri (01 … 08)
└── matematik\                   ← Kinematik ve dinamik notları
```

`kod\` klasöründe (paralel hazırlanan) örnek scriptler:

| Script | Ne yapar |
|---|---|
| [`01_port_bul.py`](../kod/01_port_bul.py) | Kolların bağlı olduğu COM portlarını bulur |
| [`02_eklemleri_oku.py`](../kod/02_eklemleri_oku.py) | Eklem açılarını canlı okur |
| [`03_tek_eklem_hareket.py`](../kod/03_tek_eklem_hareket.py) | Tek bir eklemi güvenli biçimde hareket ettirir |
| [`04_teleop_leader_follower.py`](../kod/04_teleop_leader_follower.py) | Leader → follower teleoperasyonun Python hali |
| [`05_ileri_kinematik_canli.py`](../kod/05_ileri_kinematik_canli.py) | Eklem açılarından uç noktanın konumunu hesaplar |
| [`06_kartezyen_hareket.py`](../kod/06_kartezyen_hareket.py) | X-Y-Z koordinatına göre hareket |
| [`07_kayit_oynat.py`](../kod/07_kayit_oynat.py) | Hareket kaydı ve tekrar oynatma |
| [`08_gripper.py`](../kod/08_gripper.py) | Tutucu (gripper) aç/kapa |

> 02–08 arasındaki scriptler robot bağlı değilken `--sim` bayrağıyla da çalışır (ör. `python 06_kartezyen_hareket.py --sim`). Ayrıntılar: [`kod/README.md`](../kod/README.md)

Matematik için: [`../matematik/KINEMATIK_VE_DINAMIK.md`](../matematik/KINEMATIK_VE_DINAMIK.md)

---

## 3. Öğrenme yol haritası

| Gün / Aşama | Hedef | Okunacak | Süre (tahmini) |
|---|---|---|---|
| **1. gün — Kutu açma ve bağlantı** | Parçaları tanı, **doğru adaptörü doğru kola tak** (5V leader, 12V follower), USB ile bağla, COM portları gör, yazılımı kur | 01, 02, 03 | 2–3 saat |
| **2. gün — Kalibrasyon ve teleop** | Her iki kolu kalibre et, leader ile follower'ı sür, isteğe bağlı kamera ekle | 04, 05, 06 | 2 saat |
| **3. aşama — Python** | Eklemleri kodla oku/yaz, kendi hareketini programla | `kod\01…08`, 06 | 1 hafta (yarım günlük oturumlar) |
| **4. aşama — Matematik** | Eklem açısı ↔ uç konum (ileri/ters kinematik), DH parametreleri, tork | `matematik\KINEMATIK_VE_DINAMIK.md`, `kod\05`, `kod\06` | 1–2 hafta |
| **5. aşama — Yapay zeka / öğrenme** | Kamera + veri kaydı (≥50 bölüm), ACT eğitimi, robotu politikayla çalıştırma; sonra SmolVLA | 07 | 1–2 hafta (eğitim GPU'ya bağlı) |

### En kısa "ilk hareket" yolu (özet)

1. **Adaptörleri kontrol et**: Follower = **12V**, Leader = **5V**. (Karıştırmak motor yakabilir — bkz. [02](02_BILGISAYARA_BAGLAMA.md).)
2. Miniforge kur → `conda create -n lerobot python=3.12` → LeRobot'u `[feetech]` ile kur ([03](03_YAZILIM_KURULUMU.md)).
3. `lerobot-find-port` ile iki COM portunu bul (ör. `COM3`, `COM4`).
4. Assembled kitte motor ID'leri fabrikada yazılı geldiği için **ID ayarını atla**, doğrudan **kalibrasyon** yap ([04](04_KALIBRASYON_VE_MOTOR_ID.md)).
5. `lerobot-teleoperate` ile leader'ı oynat, follower'ın takip ettiğini gör ([05](05_LEADER_KOL_ILE_KONTROL.md)).

---

## 4. Altın kurallar (bunları unutmayın)

1. **Voltaj**: Leader **5V**, follower **12V**. Adaptör etiketini okumadan takmayın.
2. **USB güç vermez**: Her kolun hem adaptörü hem USB kablosu takılı olmalı.
3. **Aynı `id` adı**: Kalibrasyonda verdiğiniz isimleri (ör. `takipci_kol`, `lider_kol`) tüm komutlarda **aynen** kullanın; LeRobot kalibrasyon dosyasını bu isimle bulur.
4. **Program kapanınca follower gevşer**: Varsayılan ayarda bağlantı kesilince tork kapanır ve kol yerçekimiyle düşebilir. Programı durdurmadan önce kolu dinlenme pozisyonuna getirin veya elinizle destekleyin.
5. **Çalışma alanını boşaltın**, yüzünüzü ve elinizi follower kolun menzilinden uzak tutun.

---

## Kaynaklar

* LeRobot SO-101 dokümanı: https://huggingface.co/docs/lerobot/so101
* LeRobot kurulum: https://huggingface.co/docs/lerobot/installation
* LeRobot gerçek robotla taklit öğrenme: https://huggingface.co/docs/lerobot/il_robots
* Seeed wiki (SO-101 + LeRobot): https://wiki.seeedstudio.com/lerobot_so100m_new/
* Seeed ürün sayfası: https://www.seeedstudio.com/SO-ARM101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html
* OpenZeka ürün sayfası: https://openzeka.com/urun/so-101-pro-kit/ (sayfa içeriği otomatik okunamadı — **DOĞRULANMADI**)
