# 02 — Bilgisayara Bağlama (Windows 11)

Hedef: Her iki kolu güvenle enerjilendirmek, USB ile bağlamak ve Windows'ta **hangi kolun hangi COM portta** olduğunu bulmak.

---

## ⚠️ Önce şunu okuyun: 5V / 12V karıştırma tehlikesi

| Kol | Servo sınıfı | Doğru adaptör |
|---|---|---|
| **Leader** (tutamaklı, kumanda) | 7.4V STS3215 | **5V** |
| **Follower** (gripper çeneli, robot) | 12V STS3215 | **12V** |

* **12V adaptörü leader'a takmak**, 7.4V servolara aşırı gerilim verir → **servolar ve kart kalıcı olarak hasar görebilir**.
* **5V adaptörü follower'a takmak** genelde hasar vermez ama follower **güçsüz kalır**, titrer, ağır yükte duramaz, kalibrasyon/teleop düzgün çalışmaz.
* Seeed: "Pro sürümde leader her adımda 5V ile, follower her adımda 12V ile kalibre edilmeli ve çalıştırılmalı."

**Pratik öneri:** Adaptörlerin üzerine ve kolların tabanına renkli bant/etiket yapıştırın: "LEADER — 5V", "FOLLOWER — 12V".

---

## 1. Fiziksel kurulum (adım adım)

1. **Kolları masaya sabitleyin.** Kitle gelen kelepçelerle (fixing clips) tabanı masaya sıkın. Follower hızlı hareket ettiğinde devrilmemesi için bu şarttır.
2. **Kolları dinlenme pozisyonuna getirin** (katlanmış, gripper masaya yakın).
3. **Güç: Leader'a 5V adaptörü** takın (sürücü kartındaki DC jak). Prizi en son takın.
4. **Güç: Follower'a 12V adaptörü** takın.
5. **USB-C kablolarını** her iki sürücü kartından bilgisayara takın. Mümkünse **doğrudan bilgisayarın USB portlarına** takın; ucuz pasif USB çoklayıcılardan kaçının.
6. **USB güç vermez!** Servolar adaptör olmadan çalışmaz; motorları bulamama hatalarının en sık nedeni adaptörün takılı olmamasıdır.

```
 [5V adaptör] ──DC──► [LEADER kartı] ──USB-C──┐
                                              ├──► Windows 11 PC
 [12V adaptör]──DC──► [FOLLOWER kartı]──USB-C─┘
```

---

## 2. Sürücü (driver) ve COM port

### 2.1 Hangi USB-seri çip?

Seeed belgeleri sürücü kartındaki USB-seri çipin adını **belirtmiyor** (**DOĞRULANMADI**). Bu tür kartlarda sık rastlanan çipler WCH firmasının **CH343** veya **CH340** çipleridir. Hangisi olduğunu Aygıt Yöneticisi size söyleyecektir:

| Aygıt Yöneticisi'nde görünen | Anlamı | Yapılacak |
|---|---|---|
| **"USB Seri Cihaz (COMx)"** / "USB Serial Device (COMx)" | Windows'un yerleşik CDC sürücüsü yüklenmiş (CH343 ve benzeri çiplerde tipik) | Hiçbir şey — hazır |
| **"USB-SERIAL CH340 (COMx)"** | CH340 sürücüsü yüklü | Hazır |
| **"USB-Enhanced-SERIAL CH343 (COMx)"** | WCH CH343 sürücüsü yüklü | Hazır |
| Sarı ünlem ⚠ ile "Bilinmeyen aygıt" / "USB Serial" (Diğer aygıtlar altında) | Sürücü yok | Aşağıdaki "Sürücü yükleme" adımı |

### 2.2 Aygıt Yöneticisi'nde COM portu bulma

1. `Win + X` → **Aygıt Yöneticisi**'ni açın.
2. **Bağlantı Noktaları (COM ve LPT)** başlığını genişletin.
3. Sadece **leader** kolun USB kablosunu takın → beliren satırdaki **COM numarasını** not edin (ör. `COM3`).
4. Sonra **follower** kolun USB kablosunu takın → yeni beliren numarayı not edin (ör. `COM4`).

> COM numaraları aynı USB yuvası kullanıldığı sürece genellikle sabit kalır. Kabloyu **başka yuvaya** takarsanız numara değişebilir; bu yüzden her zaman aynı yuvayı kullanın.

PowerShell'den de bakabilirsiniz:

```powershell
Get-CimInstance Win32_SerialPort | Select-Object DeviceID, Name
# veya (daha kapsamlı, CDC cihazları da listeler):
Get-PnpDevice -Class Ports -PresentOnly | Select-Object FriendlyName, Status
```

### 2.3 Sürücü yükleme (sadece gerekirse)

* Önce **Windows Update → Gelişmiş seçenekler → İsteğe bağlı güncelleştirmeler → Sürücü güncelleştirmeleri** altına bakın; WCH sürücüleri çoğu zaman buradan gelir.
* Gelmezse sürücüyü **yalnızca üreticinin resmi sitesinden** indirin (WCH, wch-ic.com):
  * CH340/CH341 için: **CH341SER.EXE**
  * CH343 için: **CH343SER.EXE**
* Kurulumdan sonra USB'yi çıkarıp takın, Aygıt Yöneticisi'nde COM portu görün.
* Üçüncü taraf "driver pack" sitelerinden sürücü indirmeyin.

> Çip adını kesin öğrenmek için: Aygıt Yöneticisi → aygıta sağ tık → **Özellikler → Ayrıntılar → Donanım Kimlikleri**. `VID_1A86` WCH firmasıdır; `PID_7523` CH340, `PID_55D3` CH343'e karşılık gelir (yaygın bilinen değerler — **kitinizde DOĞRULANMADI**).

---

## 3. LeRobot ile port bulma: `lerobot-find-port`

Yazılımı kurduktan sonra ([03](03_YAZILIM_KURULUMU.md)) en güvenilir yöntem budur. Windows'ta bu komut portları pyserial ile listeler ve `COM3` gibi isimler verir.

```powershell
conda activate lerobot
lerobot-find-port
```

Ekranda olacaklar:

```
Finding all available ports for the MotorBus.
['COM3', 'COM4']
Remove the USB cable from your MotorsBus and press Enter when done.
```

1. Şimdi **bir kolun** (ör. follower) USB kablosunu çıkarın, **Enter**'a basın.
2. Program: `The port of this MotorsBus is COM4` → bu follower'ın portudur.
3. Kabloyu geri takın. Aynı işlemi diğer kol için tekrarlayın.

Bulduğunuz değerleri bir yere yazın:

```
LEADER   = COM3   (5V)
FOLLOWER = COM4   (12V)
```

Python ile yapmak isterseniz: [`../kod/01_port_bul.py`](../kod/01_port_bul.py)

---

## 4. Kontrol listesi (Bağlantı tamam mı?)

- [ ] Leader 5V, follower 12V adaptörde, prizler takılı
- [ ] İki USB-C kablosu bilgisayarda
- [ ] Aygıt Yöneticisi'nde iki COM port görünüyor, sarı ünlem yok
- [ ] Hangi COM'un hangi kol olduğunu not ettim
- [ ] Kollar masaya sabit, çevrede engel yok

Sonraki adım: [03 — Yazılım Kurulumu](03_YAZILIM_KURULUMU.md)

---

## Kaynaklar

* LeRobot SO-101 (find-port, güç + USB birlikte): https://huggingface.co/docs/lerobot/so101
* LeRobot `lerobot_find_port.py` (Windows'ta pyserial ile COM listesi): https://github.com/huggingface/lerobot/blob/main/src/lerobot/scripts/lerobot_find_port.py
* Seeed wiki — Pro: leader 5V, follower 12V; "USB güç vermez" uyarısı: https://wiki.seeedstudio.com/lerobot_so100m_new/
* Seeed kurs bölüm 6 — voltaj uyarıları: https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
* Seeed sürücü kartı (DC jak 5.5×2.1 mm, 5–12V, jumper/lehim köprüsü): https://wiki.seeedstudio.com/bus_servo_driver_board/
* Windows'ta COM5/COM6 biçiminde görünmesi (topluluk yazısı): https://zenn.dev/komination/articles/464cb07be1b77f
* CH343 sürücüsü / CDC notu (Waveshare, farklı ürün — gösterge niteliğinde): https://www.waveshare.com/wiki/CH343_USB_UART_Board_(type_A)
* CH340 sürücü kurulumu (genel): https://learn.sparkfun.com/tutorials/how-to-install-ch340-drivers/all
* **DOĞRULANMADI:** Sürücü kartındaki USB-seri çipin modeli; VID/PID değerlerinin bu kitte geçerliliği.
