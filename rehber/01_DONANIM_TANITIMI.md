# 01 — Donanım Tanıtımı

Bu bölümde kutudan çıkanları, eklemlerin adlarını, servo motorları ve leader/follower farkını öğreneceksiniz.

---

## 1. Kutudan çıkanlar (Assembled Kit Pro)

Seeed'in parça listesine göre Pro kitte şunlar vardır (assembled = **montajı yapılmış** sürüm):

| Parça | Adet | Not |
|---|---|---|
| Follower kol (montajlı) | 1 | 6 × **12V** STS3215 servo, hepsi 1:345 dişli |
| Leader kol (montajlı) | 1 | 6 × **7.4V** STS3215 servo, **karışık dişli oranları** (aşağıda) |
| Servo sürücü kartı ("Servo Driver Board for LeRobot") | 2 | Her kola bir tane; USB-C ve DC güç girişi var |
| Güç adaptörü **5V** | 1 | **Leader** için (Seeed sayfası 5V 3A diyor; bazı satıcılar 5V 4A yazıyor — etiketi kontrol edin) |
| Güç adaptörü **12V** | 1 | **Follower** için (12V 2A) |
| USB-C kablo | 2 | Bilgisayar ↔ sürücü kartı |
| Masa kelepçeleri (fixing clips), vida/saplama | 4 / 8+8 | Kolları masaya sabitlemek için |
| USB kamera (32×32 mm) | 1 | Seeed "assembled" paket listesinde geçiyor — **DOĞRULANMADI** (kutunuzu kontrol edin) |

> Assembled Pro kit Seeed'de "kurulumdan ilk deneye 30 dakikadan az" diye tanıtılıyor ve kamera dahil olarak listeleniyor.

---

## 2. Eklemler: İsimler ve Türkçe karşılıkları

SO-101 **6 serbestlik dereceli (6-DOF)** bir koldur: 5 eklem kolu konumlandırır, 6. motor tutucuyu (gripper) açıp kapar.
LeRobot yazılımında motorlar **bu isimlerle** ve **bu ID'lerle** tanımlıdır (kaynak: `so_follower.py`):

| ID | LeRobot adı | Türkçe | Ne yapar | İnsan kolundaki karşılığı |
|---|---|---|---|---|
| 1 | `shoulder_pan` | Omuz dönüşü (taban dönüşü) | Tüm kolu dikey eksen etrafında sağa-sola döndürür | Gövdeyi döndürmek |
| 2 | `shoulder_lift` | Omuz kaldırma | Kolu öne-arkaya / yukarı-aşağı kaldırır | Kolu omuzdan kaldırmak |
| 3 | `elbow_flex` | Dirsek bükme | Ön kolu büker | Dirseği bükmek |
| 4 | `wrist_flex` | Bilek bükme | Bileği yukarı-aşağı büker | Bileği bükmek |
| 5 | `wrist_roll` | Bilek dönüşü | Tutucuyu kendi ekseni etrafında çevirir (tam tur dönebilen tek eklem) | Tornavida çevirmek |
| 6 | `gripper` | Tutucu / kıskaç | Çeneyi açar-kapar | Parmaklarla kavramak |

### ASCII şema (follower kol, yandan görünüş)

```
                         (5) wrist_roll  ⟲  bilek dönüşü
                                 │
           (4) wrist_flex ●──────┤══╗
              bilek bükme │      │  ║  (6) gripper (tutucu)
                          │      └══╝
          ön kol (forearm)│
                          │
  (3) elbow_flex ●────────┘
     dirsek bükme \
                   \  üst kol (upper arm)
                    \
   (2) shoulder_lift ●   omuz kaldırma
                     │
   (1) shoulder_pan  ⟲   omuz/taban dönüşü (dikey eksen)
              ┌──────┴──────┐
              │    TABAN    │  ← sürücü kartı + USB-C + DC güç girişi
              └─────────────┘
   ═════════════ MASA (kelepçe ile sabitli) ═════════════
```

Leader kol aynı geometriye sahiptir; tek fark **ucunda bir tutamak (handle) ve tetik (trigger)** bulunmasıdır. Tetiği sıktığınızda follower'ın gripper'ı kapanır.

---

## 3. Leader ve Follower farkı

| Özellik | Leader (kumanda) | Follower (robot) |
|---|---|---|
| Görev | Sizin hareketinizi **ölçer** | Hareketi **uygular** |
| Motorlar torklu mu? | Hayır — teleop sırasında **tork kapalı**, elle serbest hareket eder | Evet — tork açık, konum kontrolü yapar |
| Servo voltajı | **7.4V** sınıfı STS3215 | **12V** sınıfı STS3215 (Pro kit) |
| Adaptör | **5V** | **12V** |
| Dişli oranları | Karışık (1/191, 1/345, 1/147) | Hepsi 1/345 |
| LeRobot tipi | `--teleop.type=so101_leader` | `--robot.type=so101_follower` |
| Uç | Tutamak + tetik | Gripper çenesi |

### Leader kolun dişli oranları neden farklı?

Leader'ın hem **kendi ağırlığını taşıması** (bırakınca çökmemesi) hem de **elle zorlanmadan hareket etmesi** gerekir. Bu yüzden farklı dişli oranlı servolar kullanılır:

| Leader eklemi | Motor ID | Dişli oranı | Seeed servo kodu |
|---|---|---|---|
| Base / Shoulder Pan | 1 | 1 / 191 | ST-3215-C044 (7.4V) |
| Shoulder Lift | 2 | 1 / 345 | ST-3215-C001 (7.4V) |
| Elbow Flex | 3 | 1 / 191 | ST-3215-C044 (7.4V) |
| Wrist Flex | 4 | 1 / 147 | ST-3215-C046 (7.4V) |
| Wrist Roll | 5 | 1 / 147 | ST-3215-C046 (7.4V) |
| Gripper | 6 | 1 / 147 | ST-3215-C046 (7.4V) |

Follower: 6 × 1/345 (Pro kitte **12V**, Seeed kodu C018 veya C047).

> Assembled kitte bu servolar zaten doğru yerlere takılı gelir. Ama bir servoyu değiştirmeniz gerekirse **aynı kodlu/oranlı** servoyu takın.

---

## 4. Servo motor: Feetech STS3215

"Akıllı seri bus servo": içinde motor, dişli kutusu, **manyetik enkoder** ve küçük bir mikrodenetleyici bulunur.

| Özellik | Değer | Not |
|---|---|---|
| Konum çözünürlüğü | **12 bit = 4096 adım / 360°** → 1 adım ≈ **0.088°** | Mutlak konum (açılışta sıfırlanmaz) |
| Tork (12V, 1:345 — follower) | ≈ **30 kg·cm** (durma torku, 12V'ta) | Satıcı verileri |
| Tork (7.4V, 1:345 — C001) | ≈ 19 kg·cm | Seeed sayfası; **kesin değer DOĞRULANMADI** |
| Durma akımı (12V) | ≈ 2.7 A | Waveshare verisi |
| Haberleşme | **Yarı çift yönlü (half-duplex) TTL UART**, tek kablo üzerinden veri | "Bus" = hepsi aynı hatta zincirlenir |
| Baud hızı | 38.4 kbps – **1 Mbps** (varsayılan 1 000 000) | LeRobot 1 Mbps kullanır |
| ID aralığı | 0 – 253 | SO-101'de 1…6 |
| Geri bildirim | Konum, hız, yük, voltaj, sıcaklık, akım | Python ile okunabilir |
| Çalışma sıcaklığı | 0 – 40 °C (Seeed) | Aşırı ısınmada koruma devreye girer |

### "Bus" ne demek?

Her servoda iki adet 3 pinli konnektör vardır. Motorlar **zincir (daisy-chain)** şeklinde birbirine bağlanır; ilk motor (ID 1, `shoulder_pan`) sürücü kartına bağlıdır. Bilgisayar tek bir seri hat üzerinden "ID 3, şu konuma git" veya "ID 5, konumunu söyle" der. Her motor yalnızca kendi ID'sine gelen mesaja cevap verir. Bu yüzden **ID'ler benzersiz olmalıdır**.

```
PC ──USB-C── [Sürücü kartı] ──3pin── [ID1] ──3pin── [ID2] ── [ID3] ── [ID4] ── [ID5] ── [ID6]
                  ▲
             DC güç (5V veya 12V)
```

### Konum değerleri (yazılımda ne görürsünüz?)

* Ham değer: 0 … 4095 (motorun içinde).
* LeRobot kalibrasyondan sonra değerleri **normalize** eder: gövde eklemleri için varsayılan olarak **derece** (`use_degrees=True`), gripper için **0–100** (0 = açık/kapalı uçlardan biri, 100 = diğeri).

---

## 5. Servo sürücü kartı

* Kartta **USB-C** (bilgisayar), **DC jak 5.5×2.1 mm** (güç, 5–12V aralığı kabul eder ama **voltaj servolara uygun olmalı**) ve servo konnektörleri vardır.
* USB modunda çalışması için kartın arkasındaki **lehim köprüsü** kapalı ve öndeki **2 pinli jumper** takılı olmalıdır. Assembled kitte bu ayar fabrikadan hazır gelir; kurcalamayın.
* Kartın USB-seri çevirici çipi (CH340 / CH343 vb.) Seeed belgelerinde belirtilmemiştir — **DOĞRULANMADI**. Windows 11 genelde otomatik tanır; ayrıntı için [02](02_BILGISAYARA_BAGLAMA.md).

---

## Kaynaklar

* LeRobot SO-101 (dişli tablosu, montaj): https://huggingface.co/docs/lerobot/so101
* LeRobot SO follower kaynak kodu (motor isimleri/ID'leri, gripper tork sınırı): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/so_follower.py
* Seeed wiki (Pro vs Standard, servo kodları C001/C044/C046/C018/C047): https://wiki.seeedstudio.com/lerobot_so100m_new/
* Seeed ürün sayfası (parça listesi, adaptör değerleri): https://www.seeedstudio.com/SO-ARM101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html
* Seeed sürücü kartı wiki: https://wiki.seeedstudio.com/bus_servo_driver_board/ ve https://wiki.seeedstudio.com/xiao_bus_servo_adapter/
* STS3215 12V özellikleri: https://eu.robotshop.com/products/feetech-12v-30kgcm-magnetic-encoding-servo-sts3215 , https://docs.waveshare.com/ST3215_Servo
