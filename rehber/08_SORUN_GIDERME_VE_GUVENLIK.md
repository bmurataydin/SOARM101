# 08 — Sorun Giderme ve Güvenlik

---

## A. GÜVENLİK

### A.1 Elektrik

| Kural | Açıklama |
|---|---|
| **Leader = 5V, Follower = 12V** | 12V'u leader'a takmak 7.4V servoları yakabilir. Adaptörleri ve kolları etiketleyin. |
| Adaptörü takmadan önce bak | Her seferinde etiketteki "OUTPUT" değerini okuyun. |
| Islak/iletken yüzeyden uzak | Kartların altı açık devredir; metal masa üzerinde yalıtkan altlık kullanın. |
| Gözetimsiz bırakmayın | Gün sonunda adaptörleri prizden çekin. |
| Kablo sıkışması | Kablolar eklem aralarında ezilmesin; teleop öncesi kablo yolunu kontrol edin. |

### A.2 Mekanik

* Follower 12V servolarla **güçlü** (eklem başına ≈30 kg·cm). Yüz ve gözü menzil dışında tutun; çocuklar/izleyiciler mesafede olsun.
* Kolları **masaya kelepçeleyin**.
* Program durunca follower **gevşer ve düşer** (varsayılan). Durdurmadan önce kolu dinlenme pozuna getirin.
* **Acil durdurma:** `Ctrl+C` veya en hızlısı **follower'ın 12V fişini çekmek**. Fiş erişilebilir yerde olsun.
* Yapay zeka politikasını ilk çalıştırırken hız/menzil beklenmedik olabilir; kırılacak nesne koymayın, gerekirse `--robot.max_relative_target` ile adım büyüklüğünü sınırlayın.
* Gripper parmak sıkıştırabilir; elinizi çenenin arasına sokmayın.

### A.3 Isı

* STS3215 servolar sürekli yük altında ısınır (çalışma aralığı 0–40 °C ortam). Kol bir yere dayanmış ve zorlanıyorsa servo kısa sürede çok ısınır.
* LeRobot follower gripper'ını yazılımda **%50 tork ve %50 akım** ile sınırlar; yine de nesneyi uzun süre sıkıştırmayın.
* 10–15 dakikalık kullanımdan sonra kısa mola; dokunulamayacak kadar sıcak servo → güç kesin, soğutun.

---

## B. SORUN GİDERME

### B.1 Bağlantı ve port

| Belirti | Olası neden | Çözüm |
|---|---|---|
| Aygıt Yöneticisi'nde COM yok / sarı ünlem | Sürücü yok, kablo yalnızca şarj kablosu | Başka USB-C **veri** kablosu deneyin; Windows Update isteğe bağlı sürücüler; WCH'nin resmi sitesinden CH340/CH343 sürücüsü ([02](02_BILGISAYARA_BAGLAMA.md)) |
| `lerobot-find-port` boş liste | Ortam açık değil / pyserial yok | `conda activate lerobot`; `pip install -e ".[feetech,core_scripts]"` |
| `Could not connect on port 'COM4'` / "Access is denied" / "PermissionError" | Port **başka program tarafından açık** (başka terminaldeki LeRobot, Arduino IDE, Feetech FD aracı, seri monitör) | Diğer programları/terminalleri kapatın; USB'yi çıkarıp takın. (Linux'taki `chmod 666` Windows'ta gerekmez.) |
| COM numarası değişti | Farklı USB yuvası | Hep aynı yuvayı kullanın; `lerobot-find-port` ile tekrar bulun |
| Leader ile follower portları karıştı | — | Teleopta follower titrer/hareket etmez; portları `lerobot-find-port` ile doğrulayın |

### B.2 Motorlar bulunamıyor

| Hata | Çözüm |
|---|---|
| `Motor 'gripper' was not found` / `Missing motor IDs` / `Failed to sync read 'Present_Position'` | 1) **Adaptör takılı mı?** (USB güç vermez) 2) Doğru voltaj mı? 3) Sürücü kartından ilk motora ve motorlar arasındaki 3 pinli kablolar tam oturmuş mu? 4) Doğru porta mı bağlanıyorsunuz (leader portuna follower komutu)? 5) Hâlâ olmuyorsa tek motor ID sorunu olabilir → [04 §1](04_KALIBRASYON_VE_MOTOR_ID.md) |
| Sadece bir motor yanıt vermiyor | O motorun kablosu/konnektörü; kabloyu değiştirip deneyin. Servo değişmişse yeni servonun ID'sini ayarlayın. |
| Ara sıra kopma ("There is no status packet") | Gevşek kablo, zayıf adaptör, uzun/kaliteli olmayan USB kablo, USB hub. Doğrudan PC portu kullanın. |

### B.3 Kalibrasyon sorunları

| Belirti | Çözüm |
|---|---|
| Follower bir eklemi **ters** yönde hareket ettiriyor | İlgili kolu yeniden kalibre edin |
| Follower leader'ı **kaymalı** takip ediyor (ör. leader düz, follower eğik) | Her iki kolu da yeniden kalibre edin; orta pozu dikkatle verin |
| `Magnitude 30841 exceeds 2047` gibi hata | Kolun gücünü kesip açın, yeniden kalibre edin. Sürerse Seeed'in "orta pozisyon kalibrasyon aracı"nı kullanın (Seeed wiki SSS) |
| Kalibrasyonda wrist_roll değeri değişmiyor | Seeed'e göre bazı sürümlerde normal (tam tur eklem) |
| Komut yeniden kalibrasyon istemiyor | Aynı `id` için dosya var; istemde `c` yazın veya `.json`'u silin: `$HOME\.cache\huggingface\lerobot\calibration\...` |
| Teleopta "kalibrasyon yok" diyor | `--robot.id` / `--teleop.id` kalibrasyondakinden farklı yazılmış |

### B.4 Hareket ve güç

| Belirti | Olası neden | Çözüm |
|---|---|---|
| Follower titriyor, yükte düşüyor | 5V adaptör follower'a takılmış | 12V adaptör takın |
| Follower başlangıçta sert sıçrıyor | Leader ile follower pozları çok farklı | Başlamadan önce iki kolu benzer poza getirin; `--robot.max_relative_target` |
| Gripper kapanmıyor / zayıf | Kalibrasyonda gripper uçları eksik kaydedildi; yazılım tork sınırı (%50) | Gripper'ı tam açık/tam kapalı ile yeniden kalibre edin; ağır nesne denemeyin |
| Gripper sürekli vızıldıyor, ısınıyor | Nesneyi sıkıştırıyor, hedefe ulaşamıyor | Tetiği biraz gevşetin |
| Servo aşırı ısındı, tepki vermiyor | Aşırı yük/ısı koruması | Gücü kesin, 10–15 dk soğutun, kolun bir yere takılıp takılmadığını kontrol edin |
| Program kapanınca kol düştü | `disable_torque_on_disconnect=True` (varsayılan) | Durdurmadan önce kolu indirin |

### B.5 Yazılım / kurulum

| Hata | Çözüm |
|---|---|
| `conda` tanınmıyor | "Miniforge Prompt" kullanın veya `conda init powershell` + terminali yeniden açın |
| `lerobot-...` komutu bulunamadı | `conda activate lerobot` yapılmamış veya kurulum `lerobot` klasöründe yapılmamış |
| `Requires-Python >=3.12` | Ortamı Python 3.12 ile yeniden oluşturun |
| `No valid stream found in input file` / video hataları | `conda install -y ffmpeg=7.1.1 -c conda-forge` |
| `cv2` import hatası | `pip install opencv-python` |
| Kamera açılmıyor / siyah görüntü | Başka program (Teams, Zoom, Kamera uygulaması) kamerayı kullanıyor; numarayı `lerobot-find-cameras opencv` ile doğrulayın |
| `frame width/height do not match` | Kameranın desteklemediği çözünürlük istenmiş; `find-cameras` çıktısındaki değerleri kullanın |
| Kayıtta klavye kısayolları çalışmıyor | Terminal penceresi odakta olsun; `n` / `r` / `q` harflerini deneyin |
| Rerun penceresi açılmıyor/çöküyor | Seeed'in önerisi: `pip install rerun-sdk==0.23` (eski sürüm; **yalnızca sorun varsa**) |
| `torch.cuda.is_available()` → False | CPU sürümü torch kurulu; pytorch.org'dan CUDA'lı Windows sürümünü kurun ([03 §5](03_YAZILIM_KURULUMU.md)) |
| SmolVLA "feature mismatch" | `--rename_map` eksik veya kamera adları farklı |
| PowerShell'de komut satır ortasında bölünüyor | Satır sonundaki **`** sonrasında boşluk kalmış; ya da komutu tek satıra yazın |

### B.6 Hâlâ çözülmediyse

1. `lerobot-info` çıktısını ve tam hata metnini kaydedin.
2. LeRobot GitHub Issues'ta arayın: https://github.com/huggingface/lerobot/issues
3. LeRobot Discord: https://discord.com/invite/s3KuuzsPFb
4. Seeed wiki SSS bölümü: https://wiki.seeedstudio.com/lerobot_so100m_new/
5. Türkiye distribütörü OpenZeka destek: https://openzeka.com/urun/so-101-pro-kit/

---

## Kaynaklar

* Seeed wiki SSS (Motor not found, Could not connect, ffmpeg 7.1.1, Magnitude hatası, rerun 0.23, yeniden kalibrasyon): https://wiki.seeedstudio.com/lerobot_so100m_new/
* Seeed kurs bölüm 6 (voltaj uyarıları, USB güç vermez): https://wiki.seeedstudio.com/robotics/soarm_physical_ai_course_chapter_6/
* LeRobot SO-101 (kablo/güç kontrolü): https://huggingface.co/docs/lerobot/so101
* LeRobot SO follower kodu (gripper tork/akım sınırları): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/so_follower.py
* LeRobot SO follower yapılandırması (`disable_torque_on_disconnect`, `max_relative_target`): https://github.com/huggingface/lerobot/blob/main/src/lerobot/robots/so_follower/config_so_follower.py
* LeRobot kameralar: https://huggingface.co/docs/lerobot/cameras
* Windows'ta LeRobot (cv2 hatası, WSL2 kopmaları): https://zenn.dev/komination/articles/464cb07be1b77f
* STS3215 özellikleri (12V, ~30 kg·cm, 2.7 A durma akımı): https://docs.waveshare.com/ST3215_Servo
* **DOĞRULANMADI:** Windows'a özgü hata metinleri ("Access is denied" vb.) genel pyserial davranışına dayanır; ilgili SSS maddeleri Linux için yazılmıştır.
