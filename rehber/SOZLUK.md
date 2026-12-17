# SÖZLÜK — Terimler

Alfabetik değil, **konu gruplarına** göre sıralanmıştır.

---

## Robotik temel kavramlar

| Terim | Türkçe | Açıklama |
|---|---|---|
| **DOF** (Degrees of Freedom) | Serbestlik derecesi | Robotun bağımsız hareket edebildiği eksen sayısı. SO-101: 5 eklem + gripper = "6-DOF" olarak anılır. |
| **Joint** | Eklem | İki uzvu birleştiren hareketli bağlantı. SO-101'de hepsi **döner (revolute)** eklemdir. |
| **Link** | Uzuv / bağlantı | İki eklem arasındaki katı parça (üst kol, ön kol…). |
| **End-effector** | Uç işlevci | Kolun ucundaki araç; burada **gripper**. |
| **Gripper** | Tutucu / kıskaç | Nesneyi kavrayan çene. |
| **Workspace** | Çalışma uzayı | Uç işlevcinin ulaşabildiği tüm noktalar. |
| **Joint space** | Eklem uzayı | Robotu eklem açılarıyla tanımlamak: (θ1…θ5). |
| **Cartesian / task space** | Kartezyen / görev uzayı | Robotu uç noktanın X-Y-Z konumu ve yönelimiyle tanımlamak. |
| **FK** (Forward Kinematics) | İleri kinematik | Eklem açıları → uç noktanın konumu. Tek ve kesin bir cevabı vardır. ([../kod/05_ileri_kinematik_canli.py](../kod/05_ileri_kinematik_canli.py)) |
| **IK** (Inverse Kinematics) | Ters kinematik | İstenen uç konum → gereken eklem açıları. Birden çok veya hiç çözüm olabilir. ([../kod/06_kartezyen_hareket.py](../kod/06_kartezyen_hareket.py)) |
| **DH parametreleri** (Denavit–Hartenberg) | — | Her eklemi 4 sayıyla (a, α, d, θ) tanımlayan standart gösterim. Bkz. [../matematik/KINEMATIK_VE_DINAMIK.md](../matematik/KINEMATIK_VE_DINAMIK.md) |
| **Jacobian** | Jakobiyen | Eklem hızlarını uç nokta hızına bağlayan matris. |
| **Singularity** | Tekillik | Kolun bazı yönlerde hareket edemediği poz (ör. tam gergin kol). |
| **Dynamics** | Dinamik | Kuvvet/tork ile hareket arasındaki ilişki (kütle, yerçekimi, ivme). |
| **Torque** | Tork / döndürme momenti | Eklemi döndüren kuvvet etkisi; kg·cm veya N·m. 1 kg·cm ≈ 0.098 N·m. |
| **Payload** | Yük kapasitesi | Kolun taşıyabileceği nesne kütlesi. |
| **Homing / home position** | Sıfır/referans pozu | Ölçümlerin başladığı referans konum. |

## SO-101 / donanım

| Terim | Açıklama |
|---|---|
| **Leader arm** | Lider / kumanda kol. İnsan elle hareket ettirir; açıları ölçülür. |
| **Follower arm** | Takipçi / robot kol. Leader'ı taklit eder veya yapay zeka ile çalışır. |
| **shoulder_pan / shoulder_lift / elbow_flex / wrist_flex / wrist_roll / gripper** | Omuz dönüşü / omuz kaldırma / dirsek bükme / bilek bükme / bilek dönüşü / tutucu (ID 1…6) |
| **Servo** | Konum kontrollü motor (motor + dişli + sensör + kontrolcü). |
| **STS3215** | Feetech'in seri bus servo modeli; 12-bit (4096 adım) manyetik enkoderli. |
| **Gear ratio** | Dişli oranı (ör. 1/345): motor 345 tur atınca çıkış mili 1 tur döner. Büyük oran = daha çok tork, daha az hız. |
| **Encoder** | Kodlayıcı; açıyı ölçen sensör. STS3215'te manyetik, mutlak. |
| **Bus / serial bus** | Tüm servoların aynı veri hattını paylaştığı zincir bağlantı. |
| **Half-duplex UART** | Aynı hat üzerinden sırayla gönderip alan seri haberleşme. |
| **Baudrate** | Seri haberleşme hızı (bit/s). SO-101: 1 000 000. |
| **Motor ID** | Bus üzerindeki her servonun benzersiz numarası (1…6). |
| **EEPROM** | Servonun kalıcı belleği; ID, baud, offset burada saklanır. |
| **Torque enable/disable** | Servonun konumu tutması (açık) veya serbest bırakması (kapalı). |
| **Homing offset** | Kalibrasyonda belirlenen, ham değeri "orta"ya kaydıran sabit. |
| **Range min/max** | Kalibrasyonda kaydedilen eklem uç değerleri. |
| **Driver board / bus servo adapter** | USB'yi servo bus'ına çeviren ve güç dağıtan kart. |
| **COM port** | Windows'ta seri port adı (COM3, COM4…). Linux'ta `/dev/ttyACM0`. |
| **CH340 / CH343** | WCH firmasının USB-seri dönüştürücü çipleri. |
| **CDC** | Windows'un dahili USB seri sınıf sürücüsü ("USB Seri Cihaz"). |

## Yazılım / LeRobot

| Terim | Açıklama |
|---|---|
| **LeRobot** | Hugging Face'in açık kaynak robot öğrenme kütüphanesi (Python). |
| **Conda / Miniforge / Miniconda** | Python ortam yöneticileri; projeye özel izole Python kurulumu sağlar. |
| **Environment (ortam)** | İzole Python kurulumu; burada adı `lerobot`. |
| **pip / extras** | Python paket yükleyici; `[feetech]` gibi ekler isteğe bağlı bağımlılıkları kurar. |
| **Editable install (`-e`)** | Kaynak kod klasöründen kurulum; kodda yaptığınız değişiklik hemen geçerli olur. |
| **Calibration** | Ham servo değerlerini ortak bir açı ölçeğine eşleme işlemi. |
| **`id` (robot.id / teleop.id)** | Kola verilen ad; kalibrasyon dosyasının adı. |
| **Teleoperation (teleop)** | Uzaktan kumanda: insan bir cihazla (leader kol) robotu yönetir. |
| **Rerun** | Eklem açılarını ve kamera görüntülerini canlı gösteren görselleştirme aracı (`--display_data=true`). |
| **ffmpeg** | Video kodlama/çözme aracı; kayıt videoları için gerekli. |
| **Hugging Face Hub** | Model ve veri setlerinin paylaşıldığı çevrimiçi depo. |
| **Token** | Hub'a erişim anahtarı; gizli tutulur. |
| **repo_id** | Hub'daki depo adı: `kullanici/depo`. |

## Yapay zeka / öğrenme

| Terim | Türkçe | Açıklama |
|---|---|---|
| **Policy** | Politika | Gözlemden (kamera + eklem açıları) eyleme (hedef eklem açıları) giden fonksiyon; robotun "beyni". |
| **Imitation learning** | Taklit öğrenme | İnsan gösterilerinden öğrenme. |
| **Behavior cloning** | Davranış klonlama | En basit taklit öğrenme: gözlem→eylem eşlemesini gözetimli öğrenme ile öğrenmek. |
| **Episode** | Bölüm | Görevin baştan sona bir kez yapılması ve kaydı. |
| **Dataset** | Veri seti | Bölümlerin toplamı (LeRobotDataset biçimi: parquet + mp4). |
| **Observation** | Gözlem | Robotun algıladığı: `observation.state` (eklem açıları), `observation.images.*`. |
| **Action** | Eylem | Robota gönderilen komut (hedef eklem açıları). |
| **ACT** (Action Chunking with Transformers) | — | Bir seferde birkaç adımlık eylem dizisi ("chunk") tahmin eden transformer tabanlı politika. Az veriyle iyi çalışır. |
| **Action chunk** | Eylem öbeği | Tek tahminde üretilen ardışık eylemler. |
| **Diffusion Policy** | Difüzyon politikası | Eylemleri gürültüden adım adım "temizleyerek" üreten politika. |
| **VLA** (Vision-Language-Action) | Görü-Dil-Eylem modeli | Görüntü + metin talimatı → eylem. |
| **SmolVLA** | — | Hugging Face'in 450M parametreli küçük VLA modeli. |
| **Pretrained / fine-tuning** | Önceden eğitilmiş / ince ayar | Büyük veride eğitilmiş modeli kendi verinizle uyarlamak. |
| **Training step** | Eğitim adımı | Bir grup (batch) veriyle bir ağırlık güncellemesi. |
| **Batch size** | Grup boyutu | Bir adımda işlenen örnek sayısı. |
| **Epoch** | Dönem | Tüm veri setinin bir kez işlenmesi. |
| **Checkpoint** | Kontrol noktası | Eğitimin kaydedilmiş ara durumu. |
| **Loss** | Kayıp | Modelin hatasının ölçüsü; eğitimde düşmesi beklenir. |
| **Inference / rollout** | Çıkarım / çalıştırma | Eğitilmiş modeli robotta çalıştırmak (`lerobot-rollout`). |
| **Overfitting** | Aşırı öğrenme | Modelin eğitim verisini ezberleyip yeni durumlarda başarısız olması. |
| **GPU / CUDA** | — | Eğitimi hızlandıran ekran kartı / NVIDIA'nın hesaplama platformu. |
| **Rename map** | Ad eşleme | Kamera adlarını modelin beklediği adlara çevirme (`--rename_map`). |
| **Cadence** | Döngü temposu | Kayıtta gerçekleşen frekans (Hz); hedef fps'e yakın olmalı. |
| **Sim-to-real** | Simülasyondan gerçeğe | Simülasyonda eğitilen modeli gerçek robota aktarma. |

---

## Kaynaklar

* LeRobot dokümanı: https://huggingface.co/docs/lerobot
* LeRobot taklit öğrenme: https://huggingface.co/docs/lerobot/il_robots
* SmolVLA: https://huggingface.co/docs/lerobot/smolvla
* LeRobot SO-101: https://huggingface.co/docs/lerobot/so101
