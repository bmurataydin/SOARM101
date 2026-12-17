# SO-ARM101 (SO-101) — Kinematik ve Dinamik

**Kapsam:** Seeed Studio "SO-ARM101 Low Cost AI Arm, assembled kit Pro" içindeki **follower** kol: 5 serbestlik dereceli (DOF) bir seri manipülatör ve bir gripper. Her eklemde bir Feetech STS3215 servo var. Pro kitte follower servolar 12 V'luk sürümdür (ST-3215-C018 ya da C047, dişli oranı 1:345).

**Referans kod:** [`so101_kinematik.py`](so101_kinematik.py). Bu belgedeki her denklemin sayısal karşılığı o dosyadadır. `python matematik\so101_kinematik.py` komutu self-test'i ve örnekleri çalıştırır.

**Birimler:** Belge boyunca açılar **radyan**, uzunluklar **metre**, torklar **N·m** cinsindendir. Aksi belirtilirse derece kullanılır.

---

## İçindekiler

0. [Hızlı başvuru (yazılım ekibi için)](#0-hızlı-başvuru-yazılım-ekibi-için)
1. [Kaynaklar ve doğrulama](#1-kaynaklar-ve-doğrulama)
2. [Varsayımlar](#2-varsayımlar)
3. [Eklem yapısı ve URDF verisi](#3-eklem-yapısı-ve-urdf-verisi)
4. [Koordinat çerçeveleri ve DH parametreleri](#4-koordinat-çerçeveleri-ve-dh-parametreleri)
5. [Homojen dönüşümler ve ileri kinematik (FK)](#5-homojen-dönüşümler-ve-ileri-kinematik-fk)
6. [Ters kinematik (IK)](#6-ters-kinematik-ik)
7. [Jacobian, tekillikler ve çalışma uzayı](#7-jacobian-tekillikler-ve-çalışma-uzayı)
8. [Dinamik: Lagrange ve Newton–Euler](#8-dinamik-lagrange-ve-newtoneuler)
9. [Yerçekimi torkları ve STS3215 kapasitesi](#9-yerçekimi-torkları-ve-sts3215-kapasitesi)
10. [Kod–denklem eşlemesi ve self-test sonuçları](#10-koddenklem-eşlemesi-ve-self-test-sonuçları)

---

## 0. Hızlı başvuru (yazılım ekibi için)

| Konu | Değer |
|---|---|
| LeRobot açı birimi (güncel `main`, `use_degrees=True` varsayılan) | Gövde eklemleri **derece** cinsinden verilir. **0°, kalibrasyonda kaydedilen min–max aralığının ortasıdır.** Gripper ise 0–100 arasıdır (0 kapalı, 100 açık). |
| LeRobot eski modu (`use_degrees=False`) | Gövde eklemleri −100…+100 arasıdır: $\text{derece}=\text{norm}\cdot\frac{(\max-\min)}{200}\cdot\frac{360}{4095}$ |
| LeRobot → URDF | $q_i = \mathrm{deg2rad}(\text{LeRobot}_i)$. İşaret değişmez. LeRobot'un kendi `RobotKinematics` sınıfı da tam olarak bunu yapar. |
| URDF → DH | $\theta_i = s_i\thinspace q_i + \theta^{\text{off}}_i$, burada $s_i=-1$ (tüm eklemler) ve $\theta^{\text{off}} = (0,\ 76.032°,\ -73.825°,\ 87.793°,\ 0)$. |
| q = 0 pozu (LeRobot sıfırı) | Üst kol neredeyse dik, ön kol ve bilek yatay ileri ("Γ" şekli). TCP base_link'te (0.3914, 0.0000, 0.2265) m noktasındadır. |
| Yatay tam uzanmış poz | q ≈ (0, 76.03°, −73.82°, −2.21°, 0). TCP (0.4795, 0, 0.1087) m noktasındadır. |
| Maks. erişim | Pan eksenine en fazla ≈ 0.44 m yatay uzaklık, omuz noktasına en fazla ≈ 0.41 m. |
| Uç işlevci (TCP) | URDF'deki `gripper_frame_link` (sabit çene ucu). LeRobot'un varsayılan hedef çerçevesi de budur. |

---

## 1. Kaynaklar ve doğrulama

Bu belgedeki tüm ölçüler aşağıdaki **resmi dosyalardan** alındı. Hiçbiri tahmin değildir. Ham kopyalar `kaynaklar/` klasöründedir; ayrıntılı liste için `kaynaklar/KAYNAKLAR.txt` dosyasına bakın.

| Dosya | Kaynak | Sürüm |
|---|---|---|
| `so101_new_calib.urdf` | [TheRobotStudio/SO-ARM100 · Simulation/SO101](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf) | Dosyanın son değiştiği commit `385e8d7c` (2025-07-02). Repo HEAD `141aea7b` (2026-11-20). |
| `joints_properties.xml` | Aynı klasör (MuJoCo STS3215 parametreleri) | HEAD `141aea7b` |
| `lerobot_motors_bus.py` | [huggingface/lerobot · motors_bus.py](https://github.com/huggingface/lerobot/blob/main/src/lerobot/motors/motors_bus.py) | Dosya commit'i `ecb19db4` (2026-10-22). Repo HEAD `97683c4d`. |
| `lerobot_so_follower.py`, `lerobot_config_so_follower.py`, `lerobot_kinematics.py` | huggingface/lerobot `main` | HEAD `97683c4d` |
| `seeed_wiki.html` | [Seeed wiki · SO-ARM100/101](https://wiki.seeedstudio.com/lerobot_so100m_new/) | 2026-12-17 tarihinde indirildi |
| Servo verisi | [Waveshare ST3215](https://www.waveshare.com/st3215-servo.htm), [Seeed SO-ARM101 Pro ürün sayfası](https://www.seeedstudio.com/SO-ARM101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html) | 2026-12-17 tarihinde web'den |

URDF, Onshape CAD modelinden `onshape-to-robot` ile üretilmiştir (repo README'si). **"New calibration"** modelinde her eklemin sanal sıfırı, o eklemin hareket aralığının **ortasıdır**. "Old calibration" modelinde ise sıfır, kolun "yatay tam uzandığı" konumdur.

---

## 2. Varsayımlar

Her varsayım burada numaralandırıldı. Kodda da aynı numarayla geçer.

- **VARSAYIM-1 (yuvarlama):** URDF'de `1.5708` ve `3.14159` gibi rpy değerleri geçer. Bunlar CAD dışa aktarımında **yuvarlanmış** $\pi/2$ ve $\pi$ değerleri kabul edildi ve tam değerleriyle kullanıldı. $\pi/2$'nin katlarına $10^{-4}$ rad'dan daha yakın açılar "yapıştırılır". Gerçek bir açı olan `0.0486795` (wrist_roll) değiştirilmeden korunur. Bu varsayımın etkisi ham sayılara göre en fazla **3.9 µm**'dir; self-test bunu ayrıca raporlar.
- **VARSAYIM-2 (kalibrasyon sıfırı):** Fiziksel kolunuzdaki LeRobot kalibrasyonunun 0°'si, URDF'nin sıfırıyla (CAD hareket aralığının ortası) çakışık kabul edildi. LeRobot 0°'yi, **kalibrasyon sırasında sizin elle taradığınız** min–max aralığının ortası olarak tanımlar. Bu nedenle birkaç derecelik fark olabilir. Doğrulamak için kola q = 0 komutu verin ve görüntüyü §3.2'deki Γ pozuyla karşılaştırın. Gerekirse eklem bazında ofset ekleyin.
- **VARSAYIM-3 (yön):** LeRobot derecesi ile URDF açısının işareti aynı kabul edildi. LeRobot'un kendi `RobotKinematics` sınıfı `np.deg2rad` uygulayıp değeri doğrudan bu URDF'ye verir. SO follower'da `record_calibration` hiçbir motoru ters (`inverted`) tanımlamaz. Yine de donanımda her eklem için küçük bir pozitif komut verip yönü kontrol edin.
- **VARSAYIM-4 (gripper):** Gripper kinematik zincirin parçası değildir. Dinamik hesapta hareketli çene, verilen açıda (varsayılan 0) gripper gövdesine **katı bağlı** sayılır. LeRobot gripper'ı 0–100 doğrusal ölçekle verir. Repo README'sine göre bu eşleme URDF'ye henüz yansıtılmamıştır. Gripper açısına ihtiyaç olursa yaklaşık olarak $q_6 \approx -0.1745 + \frac{g}{100}(1.7453+0.1745)$ kullanılabilir; bu ölçülerek doğrulanmalıdır.
- **VARSAYIM-5 (yük):** Taşınan yük, TCP'de noktasal kütle olarak modellendi.
- **VARSAYIM-6 (kütleler):** URDF'deki kütle ve atalet değerleri CAD'den gelir ve ölçülmemiştir. Motor kütlelerinin bunlara dahil olduğu varsayıldı. Hareketli kütlenin toplamı 0.485 kg'dır (taban hariç). Kablolar dahil değildir.
- **VARSAYIM-7 (nominal tork):** 12 V STS3215 için "nominal/sürekli 10 kg·cm" değeri yalnızca ikincil satıcı listelerinde geçer. Waveshare yalnızca stall (locked-rotor) torkunu veriyor. Sürekli çalışma sınırı olarak bu değer kullanıldı.
- **VARSAYIM-8 (sürtünme/rotor):** $M,C,G$ formülleri yalnızca rijit gövdeleri içerir. Motorun yansıyan rotor ataleti, sürtünmesi ve boşluğu (backlash) dahil değildir. Bunların büyüklüğü §8.5'te tartışılıyor.

---

## 3. Eklem yapısı ve URDF verisi

### 3.1 Eklemler

| # | URDF eklemi | Motor ID | Görev | Eksen (q=0'da, base_link'te) | Limit [rad] (derece) |
|---|---|---|---|---|---|
| 1 | `shoulder_pan` | 1 | Taban dönüşü (yaw) | $-\hat z$ (dikey) | ±1.91986 (±110°) |
| 2 | `shoulder_lift` | 2 | Omuz eğilmesi (pitch) | $+\hat y$ | ±1.74533 (±100°) |
| 3 | `elbow_flex` | 3 | Dirsek (pitch) | $+\hat y$ | ±1.69 (±96.8°) |
| 4 | `wrist_flex` | 4 | Bilek eğilmesi (pitch) | $+\hat y$ | ±1.65806 (±95°) |
| 5 | `wrist_roll` | 5 | Bilek dönüşü (roll) | $-\hat x$ | −2.74385…+2.84121 (−157.2°…+162.8°) |
| 6 | `gripper` | 6 | Çene (kinematik zincirde değil) | – | −0.174533…+1.74533 |

**Yapısal gözlem:** Eklem 2, 3 ve 4'ün eksenleri **birbirine paraleldir** (yataydır). Bu yüzden bu üç eklem, taban dönüşüyle birlikte dönen bir **düşey düzlemde** hareket eden düzlemsel bir 3R zincir oluşturur. Eklem 5 bu düzlemin içinde kalan yaklaşma ekseni etrafında döner. Bu yapı IK'yı analitik olarak çözülebilir hale getirir (§6).

### 3.2 Şema (yandan görünüş, q = 0, ölçüler mm)

```
 z ↑                                  q = 0  (LeRobot "new calib" sıfırı: her eklem aralığının ORTASINDA)
   |
   |               (3) elbow_flex          (4) wrist_flex           (5) wrist_roll ekseni
   |   z=229 ───────── ◎━━━━━━━━━━━━━━━━━━━━━━━ ◎ ━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━▶ z=234
   |                  ╱       ön kol a3 = 135.0              │       d5 = 159.2            ┊
   |                 ╱  (üst kol yataydan 76.0° yukarıda)    │                             ● TCP (391.4, 226.5)
   |    üst kol     ╱   a2 = 116.0                           │  bilek ekseni ile roll ekseni
   |               ╱                                            arasında yanal 18.1 mm (y)
   |   z=117 ──── ◎ (2) shoulder_lift   (x = 69.2)
   |              │  a1 = 30.4 (pan ekseni → lift ekseni, yatay)
   |       ┃      │
   |       ┃ (1) shoulder_pan ekseni (x = 38.8, dikey)
   |   ════╩═══════════  base_link (z = 0 montaj yüzeyi)
   └──────────────────────────────────────────────────────────────────────────────────────▶ x (ileri)
```

Önemli koordinatlar (base_link, q = 0, mm): pan ekseni x = 38.84; lift ekseni (69.23, −18.28, 116.60); dirsek (97.23, −18.28, 229.17); bilek-flex (232.13, −18.28, 234.37); roll ekseni y = −0.18, z = 234.37; TCP (391.36, −0.01, 226.47).

### 3.3 URDF eklem dönüşümleri (ham veri)

URDF'de her eklem, ebeveyn link çerçevesinden çocuk link çerçevesine şu dönüşümü tanımlar:
$T = \mathrm{Trans}(xyz)\thinspace R_z(\text{yaw})R_y(\text{pitch})R_x(\text{roll})\thinspace R_z(q)$. Bu robotta bütün eksenler yereldir: `axis = 0 0 1`.

| Eklem | origin xyz [m] | origin rpy [rad] |
|---|---|---|
| shoulder_pan | (0.0388353, −8.97657e-09, 0.0624) | (3.14159, 4.18e-17, −3.14159) |
| shoulder_lift | (−0.0303992, −0.0182778, −0.0542) | (−1.5708, −1.5708, 0) |
| elbow_flex | (−0.11257, −0.028, ~0) | (~0, ~0, 1.5708) |
| wrist_flex | (−0.1349, 0.0052, ~0) | (~0, ~0, −1.5708) |
| wrist_roll | (~0, −0.0611, 0.0181) | (1.5708, **0.0486795**, 3.14159) |
| gripper_frame_joint (sabit, TCP) | (−0.0079, −0.000218121, −0.0981274) | (0, 3.14159, 0) |
| gripper (çene) | (0.0202, 0.0188, −0.0234) | (1.5708, ~0, ~0) |

### 3.4 Kütle ve atalet (URDF `<inertial>`, COM link çerçevesinde)

| Link | m [kg] | COM [m] | $I_{xx}, I_{yy}, I_{zz}$ [kg·m²] | $I_{xy}, I_{xz}, I_{yz}$ [kg·m²] |
|---|---|---|---|---|
| base_link (sabit) | 0.147 | (0.01372, −0.00005, 0.03348) | 1.147e-4, 1.361e-4, 1.304e-4 | −4.6e-7, 4.97e-6, 9.8e-8 |
| shoulder_link | 0.100006 | (−0.03076, −0.00002, −0.02527) | 8.376e-5, 8.104e-5, 2.398e-5 | 7.6e-8, −1.16e-6, 1.5e-7 |
| upper_arm_link | 0.103 | (−0.08985, −0.00838, 0.01841) | 4.080e-5, 1.473e-4, 1.425e-4 | −1.978e-5, −4.0e-8, 9e-9 |
| lower_arm_link | 0.104 | (−0.09807, 0.00324, 0.01828) | 2.874e-5, 1.598e-4, 1.453e-4 | 7.41e-6, 1.26e-6, −4.9e-8 |
| wrist_link | 0.079 | (−0.00010, −0.03861, 0.02812) | 3.683e-5, 2.539e-5, 2.100e-5 | 1.8e-8, −5.3e-8, 3.64e-6 |
| gripper_link | 0.087 | (0.00021, 0.00025, −0.02519) | 2.751e-5, 4.337e-5, 3.451e-5 | −3.4e-7, −5.74e-6, −5.2e-8 |
| moving_jaw | 0.012 | (−0.00157, −0.03002, 0.01928) | 6.61e-6, 1.89e-6, 5.29e-6 | −3.2e-7, −5.9e-9, −1.1e-7 |

Tam hassasiyetli değerler `so101_kinematik.py` içindeki `URDF_INERTIA` sözlüğündedir. Self-test bu değerlerin dosyayla birebir aynı olduğunu da kontrol eder.

---

## 4. Koordinat çerçeveleri ve DH parametreleri

### 4.1 Standart DH konvansiyonu (hatırlatma)

Standart (distal, Spong/Siciliano) DH yönteminde $i$. eklemin ekseni $z_{i-1}$'dir ve dönüşüm şöyle yazılır:

```math
A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)=
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i\\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i\\
0 & \sin\alpha_i & \cos\alpha_i & d_i\\
0&0&0&1
\end{bmatrix} \qquad (4.1)
```

Kurallar:
- $x_i$, $z_{i-1}$ ile $z_i$'nin **ortak normali** boyunca yönelir.
- $a_i$ bu normalin uzunluğudur.
- $d_i$, $z_{i-1}$ boyunca yapılan kaymadır.
- $\alpha_i$, $x_i$ etrafında $z_{i-1}$'den $z_i$'ye olan açıdır.
- $\theta_i$, $z_{i-1}$ etrafında $x_{i-1}$'den $x_i$'ye olan açıdır.

### 4.2 Çerçevelerin yerleştirilmesi (adım adım)

Bütün geometri q = 0'da base_link'te hesaplandı (§3.2). DH çerçeveleri şöyle yerleştirildi.

- **Çerçeve 0:** Pan ekseni üzerinde, montaj yüzeyinde (z = 0) durur. **$z_0$ yukarı bakar.** URDF pan ekseni $-\hat z$ olduğundan $s_1=-1$ olur. $x_0$ robotun önüne ($+\hat x$) bakar. Base_link'ten çerçeve 0'a geçiş saf bir ötelemedir:
  $T_{\text{base}}=\mathrm{Trans}(0.0388353,\thinspace -8.97657\times10^{-9},\thinspace 0)$.
- **Çerçeve 1:** $z_1$ omuz-lift ekseni boyuncadır. $z_1=-\hat y$ seçildi, dolayısıyla $s_2=-1$; bu seçimle pozitif θ kolu yukarı kaldırır. $x_1 = z_0\times z_1 = +\hat x$. Ortak normal yataydır ve $a_1 = 0.0303992$ (pan ekseni → lift ekseni). Yükseklik $d_1 = 0.0624+0.0542 = 0.1166$. $\alpha_1=+90°$.
- **Çerçeve 2, 3:** Dirsek ve bilek-flex eksenleri $z_1$'e **paraleldir**. Paralel eksenlerde ortak normal tek değildir. Standart tercih $d_i=0$ yapıldı: normal, önceki orijinden geçer. Böylece
  $a_2=\sqrt{0.11257^2+0.028^2}=0.1160000$ ve $a_3=\sqrt{0.1349^2+0.0052^2}=0.1350002$ olur.
  Fiziksel eksenler $y=-18.28$ mm düzlemindedir. DH orijinleri ise $y\approx0$ düzlemine kaydırılmıştır. Bu kayma ekseni boyunca olduğu için kinematiği değiştirmez.
- **Çerçeve 4:** $z_4$ bilek-roll ekseni boyunca **dışarı** bakar ($+\hat x$, $s_5=-1$). Bilek-flex ekseni ile roll ekseni **kesişir**, dolayısıyla $a_4=0$. $x_4=z_3\times z_4=+\hat z$ ve $\alpha_4=+90°$. Roll ekseni fiziksel bilek düzleminden 18.1 mm yana kaymıştır. DH orijini $y\approx0$'da olduğu için kalan kayma $d_4 = 0.0182778-0.0181 = 0.0001778$ m'dir (0.18 mm).
- **Çerçeve 5:** $z_5=z_4$. Orijin, roll ekseni üzerinde TCP'nin izdüşümündedir: $d_5=0.0611+0.0981274=0.1592274$.
- **Alet dönüşümü** $T_{\text{tool}}$ (çerçeve 5 → `gripper_frame_link`):

```math
T_{\text{tool}} = T_z(-0.0981274)\,R_x(\pi)\,R_z(-\beta)\;\cdot\;\mathrm{Trans}(-0.0079,\,-0.000218121,\,-0.0981274)\,R_y(\pi),\qquad \beta=0.0486795
```

  Bu çarpım sayısal olarak şuna eşittir:

```math
T_{\text{tool}}=\begin{bmatrix}-0.99882 & 0.04866 & 0 & -0.0079013\\ -0.04866 & -0.99882 & 0 & -0.0001666\\ 0&0&1&0\\0&0&0&1\end{bmatrix}
= R_z(\pi+\beta)\ \text{dönüşü} + (t_x,t_y,0)\ \text{öteleme}
```

  Yani TCP, roll ekseninden **7.9 mm** yana (q = 0'da aşağı) kaymış bir noktadır; bu nokta sabit çenenin ucudur. URDF'deki `0.0486795` rad (2.79°) açısı, roll ekseni etrafındaki sabit bir dönüş olduğu için tamamen $T_{\text{tool}}$ içine girer.

### 4.3 Standart DH tablosu

$\theta_i = s_i\thinspace q_i+\theta_i^{\text{off}}$ (q: URDF/LeRobot açısı)

| i | Eklem | $d_i$ [m] | $a_i$ [m] | $\alpha_i$ | $\theta_i^{\text{off}}$ | $s_i$ | $\theta_i$ aralığı (limitlerden) |
|---|---|---|---|---|---|---|---|
| 1 | shoulder_pan | 0.1166000 | 0.0303992 | +90° | 0 | −1 | −110° … +110° |
| 2 | shoulder_lift | 0 | 0.1160000 | 0 | +76.03204° ($\varphi_2$) | −1 | −23.97° … +176.03° |
| 3 | elbow_flex | 0 | 0.1350002 | 0 | −73.82455° ($\varphi_3-\varphi_2$) | −1 | −170.65° … +23.0° |
| 4 | wrist_flex | 0.0001778 | 0 | +90° | +87.79251° ($90°-\varphi_3$) | −1 | −7.21° … +182.79° |
| 5 | wrist_roll | 0.1592274 | 0 | 0 | 0 | −1 | −162.79° … +157.21° |

Burada $\varphi_2=\operatorname{atan2}(0.11257,\thinspace 0.028)=76.032°$ ve $\varphi_3=\operatorname{atan2}(0.0052,\thinspace 0.1349)=2.2075°$ olarak tanımlıdır. Tablonun yanında $T_{\text{base}}$ ve $T_{\text{tool}}$ dönüşümleri de kullanılır (§4.2).

### 4.4 Modified (Craig) DH tablosu

Modified DH'de dönüşüm $^{i-1}T_i = R_x(\alpha_{i-1})T_x(a_{i-1})R_z(\theta_i)T_z(d_i)$ biçimindedir. Standart çarpım $A_1\cdots A_5$, "$R_zT_z$ | $T_xR_x$" sınırlarından yeniden gruplanırsa modified tablo elde edilir. $R_x$ ile $T_x$ aynı eksende olduğu için yer değiştirebilir. Sonuç olarak tablo, standart tablonun $\alpha,a$ sütunlarının bir satır aşağı kaydırılmış halidir:

| i | $\alpha_{i-1}$ | $a_{i-1}$ [m] | $d_i$ [m] | $\theta_i$ |
|---|---|---|---|---|
| 1 | 0 | 0 | 0.1166000 | $-q_1$ |
| 2 | +90° | 0.0303992 | 0 | $-q_2+76.032°$ |
| 3 | 0 | 0.1160000 | 0 | $-q_3-73.825°$ |
| 4 | 0 | 0.1350002 | 0.0001778 | $-q_4+87.793°$ |
| 5 | +90° | 0 | 0.1592274 | $-q_5$ |

Standart tablonun son satırında $a_5=\alpha_5=0$ olduğundan $T_{\text{tool}}$ değişmez. Kodda bu tablo `fk_mdh()` fonksiyonundadır; standart DH ile farkı $10^{-16}$ mertebesindedir.

### 4.5 Üç farklı "sıfır" — en sık karıştırılan nokta

| Sıfır | Tanım | Bu belgedeki değişken | q cinsinden poz |
|---|---|---|---|
| **URDF "new calib" sıfırı = LeRobot 0°** | Her eklem hareket aralığının ortasında | $q=0$ | Γ pozu (§3.2) |
| **DH sıfırı** | $\theta=0$: tüm $x_i$'ler aynı yönde. Kol, eksen-eksen çizgileri yatay olacak şekilde dümdüz uzanır, ancak roll ekseni dik aşağı bakar ($\theta_4=0$). | $\theta=0$ | $q=(0,\ 76.03°,\ -73.82°,\ 87.79°,\ 0)$ |
| **"Old calib" / yatay uzanmış** | Kol ve bilek yatay ileri uzanır | $\theta=(0,0,0,90°,0)$ | $q\approx(0,\ 76.03°,\ -73.82°,\ -2.21°,\ 0)$ |

"Old calib" satırı bir **VARSAYIM**dır. Eksen-eksen çizgilerinin yatay olduğu poz esas alındı. TheRobotStudio'nun `so101_old_calib.urdf` dosyası bu çalışmada ayrıca analiz edilmedi. CAD parçalarının "yatay" görünümü bu pozdan 1–2° kadar farklı olabilir.

**LeRobot → DH dönüşüm zinciri:**

```math
\boxed{\ \theta_i = -\,\mathrm{deg2rad}\big(\text{LeRobot}_i\big)+\theta_i^{\text{off}},\qquad \theta^{\text{off}}=(0,\ 1.327009,\ -1.288481,\ 1.532268,\ 0)\ \text{rad}\ }
```

Eski −100…100 modunda önce $\text{derece}=\text{norm}\cdot(\text{max}-\text{min})/200\cdot 360/4095$ uygulanır. `range_min` ve `range_max` değerleri kalibrasyon JSON dosyasındadır (`~/.cache/huggingface/lerobot/calibration/robots/so101_follower/<id>.json`). Kodda bu dönüşüm `lerobot_m100_to_deg()` fonksiyonudur.

---

## 5. Homojen dönüşümler ve ileri kinematik (FK)

### 5.1 Eklem matrisleri

(4.1)'e tablo değerleri konduğunda aşağıdaki matrisler elde edilir. Kısaltmalar: $c_i=\cos\theta_i$, $s_i=\sin\theta_i$ (bu bölümde $s_i$ sinüs anlamındadır, işaret değil).

```math
A_1=\begin{bmatrix}c_1&0&s_1&a_1c_1\\ s_1&0&-c_1&a_1s_1\\0&1&0&d_1\\0&0&0&1\end{bmatrix},\quad
A_2=\begin{bmatrix}c_2&-s_2&0&a_2c_2\\ s_2&c_2&0&a_2s_2\\0&0&1&0\\0&0&0&1\end{bmatrix},\quad
A_3=\begin{bmatrix}c_3&-s_3&0&a_3c_3\\ s_3&c_3&0&a_3s_3\\0&0&1&0\\0&0&0&1\end{bmatrix}
```

```math
A_4=\begin{bmatrix}c_4&0&s_4&0\\ s_4&0&-c_4&0\\0&1&0&d_4\\0&0&0&1\end{bmatrix},\quad
A_5=\begin{bmatrix}c_5&-s_5&0&0\\ s_5&c_5&0&0\\0&0&1&d_5\\0&0&0&1\end{bmatrix}
```

Tam zincir şudur:

```math
{}^{\text{base}}T_{\text{TCP}}(q)=T_{\text{base}}\;A_1A_2A_3A_4A_5\;T_{\text{tool}} \qquad (5.1)
```

### 5.2 Kapalı form FK

Paralel eksenler sayesinde $A_2A_3$ çarpımı bir düzlemsel 2R'dir. Kısaltmalar:

- $c_{23}=\cos(\theta_2+\theta_3)$
- $\Phi=\theta_2+\theta_3+\theta_4$ (düzlemdeki toplam açı)
- $T_{\text{tool}}$ ötelemesi $t_x=-0.0079013$, $t_y=-0.0001666$

Roll'a bağlı bilek/alet ofsetleri:

```math
w_x(\theta_5)=t_x c_5-t_y s_5,\qquad w_z(\theta_5)=d_4+t_x s_5+t_y c_5 \qquad (5.2)
```

Kol düzlemindeki koordinatlar ($X$: yatay dışarı, $Y$: yukarı; omuz-lift ekseninden ölçülür):

```math
\begin{aligned}
X &= a_2c_2+a_3c_{23}+d_5\sin\Phi+w_x\cos\Phi\\
Y &= a_2s_2+a_3s_{23}-d_5\cos\Phi+w_x\sin\Phi
\end{aligned} \qquad (5.3)
```

TCP konumu (base_link), $R\equiv a_1+X$ olmak üzere:

```math
\boxed{\;
p_x = x_b + R\,c_1 + w_z\,s_1,\qquad
p_y = y_b + R\,s_1 - w_z\,c_1,\qquad
p_z = d_1 + Y\;} \qquad (5.4)
```

Burada $(x_b,y_b)=(0.0388353,\thinspace -9\times10^{-9})$ ve $d_1=0.1166$'dır.

Yönelim (çerçeve 5):

```math
R_{05}=\begin{bmatrix}c_1\cos\Phi & s_1 & c_1\sin\Phi\\ s_1\cos\Phi & -c_1 & s_1\sin\Phi\\ \sin\Phi & 0 & -\cos\Phi\end{bmatrix}R_z(\theta_5),\qquad
R_{\text{TCP}}=R_{05}\,R_z(\pi+\beta) \qquad (5.5)
```

TCP'nin yaklaşma ekseni $z_{\text{TCP}}=(c_1\sin\Phi,\ s_1\sin\Phi,\ -\cos\Phi)^T$'dir. Bu eksen her zaman kol düzleminde kalır ve düzlemdeki **pitch** açısı şöyle bulunur:

```math
\gamma=\Phi-\frac{\pi}{2}\qquad(0:\ \text{ileri yatay},\ -\tfrac{\pi}{2}:\ \text{dik aşağı}) \qquad (5.6)
```

**Sağlama (q = 0):** Bu pozda $\theta=(0,\thinspace 76.03°,\thinspace -73.82°,\thinspace 87.79°,\thinspace 0)$ ve $\Phi=90°$ olur. Buradan:

- $X=0.028+0.1349+0.15923-0.0079=0.31413$
- $R=0.34453$
- $p_x=0.0388+0.3445=0.3914$
- $p_z=0.1166+0.11777-0.0079=0.2265$

Bu değerler URDF ile birebir uyuşur.

---

## 6. Ters kinematik (IK)

### 6.1 5 DOF ile hangi görevler çözülebilir?

Uzaydaki tam bir poz 6 boyutludur (3 konum + 3 yönelim). Bu kolda ise yalnızca 5 eklem vardır, dolayısıyla **keyfi bir 6D poz genel olarak erişilemez.** Hangi alt görevlerin çözülebildiğini görmek için (5.5)'e bakalım: yaklaşma ekseni $z_{\text{TCP}}$ her zaman **taban dönüşüyle belirlenen düşey düzlemin** içindedir. Bu düzlem $z_1$ eksenine diktir. Sonuç olarak:

| Görev | Boyut | Durum |
|---|---|---|
| Konum $p$ | 3 | Çözülebilir. 2 boyutlu bir çözüm ailesi vardır (artık serbestlik: pitch ve roll). |
| Konum + pitch $\gamma$ | 4 | Çözülebilir. Roll serbesttir. |
| **Konum + pitch + roll** | **5** | **Tam (kare) problem: sonlu sayıda çözüm (≤ 4).** |
| Konum + tam yönelim | 6 | Genelde çözülemez. Yaklaşma ekseninin yaw'ı taban dönüşüne bağlıdır. Ancak en-küçük-kareler anlamında yaklaşılabilir. |

Pratikte "üstten kavrama" ($\gamma=-90°$) en sık kullanılan görevdir. Bu durumda roll serbestçe seçilir ve nesnenin yaw açısını hizalamak için kullanılır.

**Eklem limitlerinin üstten kavramaya etkisi:** Bu kısıt `ik_analytic` taramasıyla bulundu. Üstten kavramada $\Phi=0$ olduğundan $\theta_4=-(\theta_2+\theta_3)$ olmak zorundadır. wrist_flex limitine göre $\theta_4\ge-7.2°$ olduğu için bu poz ancak alçak hedeflerde mümkündür:

| Hedef yüksekliği (montaj yüzeyine göre) | Pan ekseninden erişilebilen yatay mesafe |
|---|---|
| z = 0 | 0.05–0.265 m |
| z = 0.05 m | 0.07–0.24 m |
| z = 0.10 m | Erişilemez |

Daha yüksek ya da daha uzak hedeflerde eğik bir yaklaşma ($\gamma\approx-45°\ldots-60°$) seçilmelidir.

### 6.2 Analitik (geometrik) çözüm

**Girdi:** TCP hedefi $p$, pitch $\gamma$, roll $q_5$. **Çıktı:** En fazla 4 çözüm (ön/arka × dirsek yukarı/aşağı).

1. **Roll:** $\theta_5=s_5q_5$. Buradan $w_x,w_z$ değerleri (5.2) ile hesaplanır. Ayrıca $w_y=-d_5$.
2. **Taban dönüşü:** $p$, çerçeve 0'a taşınır: $p^0=T_{\text{base}}^{-1}p$. TCP, kol düzleminden $w_z$ kadar yana kaymıştır. Yatay uzaklık $\rho^2=p^0_x{}^2+p^0_y{}^2$ ise:
```math
R=\pm\sqrt{\rho^2-w_z^2},\qquad \theta_1=\operatorname{atan2}(p^0_y,p^0_x)-\operatorname{atan2}(-w_z,\,R) \qquad (6.1)
```
   "+" kökü kolun öne uzandığı çözümdür. "−" kökü omuzun üstünden arkaya uzanan çözümdür ve genelde limit dışında kalır. $\rho<|w_z|$ ise hedef erişilemezdir.
3. **Düzlemsel koordinatlar:** $X=R-a_1$ ve $Y=p^0_z-d_1$.
4. **Bilek noktası:** $\Phi=\gamma+\pi/2$ alınır ve alet ofseti çıkarılır:
```math
u = X-(w_x\cos\Phi - w_y\sin\Phi),\qquad v = Y-(w_x\sin\Phi + w_y\cos\Phi) \qquad (6.2)
```
5. **Düzlemsel 2R (kosinüs teoremi):**
```math
\cos\theta_3=\frac{u^2+v^2-a_2^2-a_3^2}{2a_2a_3},\qquad \theta_3=\pm\arccos(\cdot) \qquad (6.3)
```
```math
\theta_2=\operatorname{atan2}(v,u)-\operatorname{atan2}\big(a_3\sin\theta_3,\ a_2+a_3\cos\theta_3\big),\qquad
\theta_4=\Phi-\theta_2-\theta_3 \qquad (6.4)
```
   $\theta_3<0$ çözümü "dirsek yukarı" konfigürasyonudur; q = 0 pozu da bu dala aittir. $|\cos\theta_3|>1$ ise bilek noktası erişilemezdir.
6. **Geri dönüşüm:** $q_i=(\theta_i-\theta_i^{\text{off}})/s_i$ hesaplanır, $[-\pi,\pi)$ aralığına sarılır ve eklem limitleri kontrol edilir.

**Örnek** (`ik_analytic`): $p=(0.25,\thinspace 0.05,\thinspace 0.10)$ m, $\gamma=-60°$, roll = 0 için:

- "ön/dirsek-yukarı" çözümü $q=(-13.32°,\thinspace -24.25°,\thinspace 21.74°,\thinspace 62.51°,\thinspace 0)$ olur ve limitler içindedir.
- "ön/dirsek-aşağı" çözümü $q_3=-169°$ gerektirir ve limit dışıdır.

### 6.3 Sayısal çözüm: Damped Least Squares (DLS)

Hata vektörü $e=x_d-x(q)$ olsun. Her iterasyonda şu güncelleme yapılır:

```math
\Delta q = J^T\big(JJ^T+\lambda^2 I\big)^{-1}e,\qquad q\leftarrow \mathrm{clip}(q+\Delta q,\ q_{\min},q_{\max}) \qquad (6.5)
```

- $\lambda$ (sönüm) tekilliğe yakın yerlerde adımı sınırlar. $\lambda=0$ alındığında yöntem Moore–Penrose sözde-tersine dönüşür.
- Artıklı görevlerde (örneğin 3D konum, 5 eklem) bu formül **en küçük normlu** $\Delta q$'yu seçer.
- Görev seçenekleri (`ik_dls(mode=...)`):
  - `pos`: $e=p_d-p$, $J=J_v$ (3×5).
  - `pose5`: konum + pitch (+ roll). Pitch satırı doğrusaldır: $\partial\gamma/\partial q=(0,s_2,s_3,s_4,0)$. Roll satırı $(0,0,0,0,1)$'dir.
  - `full`: 6D poz, en-küçük-kareler çözümü. Yönelim hatası $e_o=\tfrac12\thinspace \mathrm{vee}(R_dR^T-RR_d^T)$ ile tanımlanır.
- Uygulamada adım büyüklüğü sınırlanır (en fazla 0.2 rad) ve yakınsama olmazsa rastgele yeniden başlatma yapılır.
- Self-test sonucu: 100 rastgele erişilebilir hedefin **100'ü** $10^{-7}$ m toleransla çözüldü (ortalama ≈ 70 iterasyon). `pose5` örneği 10 iterasyonda yakınsadı.

**Ne zaman hangisi?** Analitik çözüm sabit sürelidir, bütün dalları verir ve gerçek zamanlı kontrol için idealdir. DLS ise eklem limitleri, ek kısıtlar ve "en yakın çözüm" (önceki $q$'dan başlatarak) gerektiğinde daha esnektir.

---

## 7. Jacobian, tekillikler ve çalışma uzayı

### 7.1 Geometrik Jacobian

Döner eklemler için geometrik Jacobian'ın $i$. sütunu şudur:

```math
J_i(q)= s_i\begin{bmatrix} z_{i-1}\times(p-o_{i-1})\\ z_{i-1}\end{bmatrix},\qquad
\begin{bmatrix}v\\ \omega\end{bmatrix}=J(q)\,\dot q\quad (6\times5) \qquad (7.1)
```

Burada $s_i$, $d\theta_i=s_i\thinspace dq_i$ ilişkisinden gelir. Bu robot için eksenler:

- $z_0=\hat z$
- $z_1=z_2=z_3=(s_1,\thinspace -c_1,\thinspace 0)^T$ (kol düzleminin normali)
- $z_4=(c_1\sin\Phi,\thinspace s_1\sin\Phi,\thinspace -\cos\Phi)^T$

Kod (`jacobian`) bu Jacobian'ı sonlu farkla doğrular; en büyük hata $3\times10^{-9}$'dur.

### 7.2 Tekillikler

5D görev (konum + pitch + roll) için kare bir Jacobian tanımlayalım:
Görev Jacobian'ı (5×5):

```math
J_{\text{task}}=\begin{bmatrix}J_v\\ \partial\gamma/\partial q\\ \partial q_5/\partial q\end{bmatrix}
```

Bu matrisin determinantı kapalı formda şöyle çıkar (kodla sayısal olarak doğrulandı):

```math
\boxed{\det J_{\text{task}} = -\,R\;a_2a_3\sin\theta_3},\qquad R=a_1+X \qquad (7.2)
```

Buradan iki tekillik türü çıkar:

1. **Dirsek tekilliği:** $\sin\theta_3=0$. $\theta_3=0$ kolun dümdüz uzandığı durumdur: erişim sınırı, $q_3=-73.8°$. $\theta_3=\pm\pi$ kolun tamamen katlandığı durumdur ve limitler dışındadır. Bu konumlarda bilek noktası radyal yönde hareket edemez.
2. **Omuz tekilliği:** $R=0$, yani TCP pan ekseninin hemen üstünde ya da altındadır (yanal ofset $|w_z|$ kadar). Bu durumda $\theta_1$ belirsizleşir; IK'da $\rho\to|w_z|$ olur.

Yalnızca konum görevi için ($J_v$, 3×5) eklem 4 artıklık sağlar. Dirsek dümdüz olsa bile bilek-flex ile hareket mümkündür: $\sigma_{\min}(J_v)=0.11$, yani tekil değildir. Bu nedenle tekillik, **görev tanımına göre** değerlendirilmelidir.

Kod, $\theta_3=0$, $\theta_3=\pi$ ve omuz tekilliği için $\sigma_{\min}(J_{\text{task}})\approx10^{-17}$ verir (`demo()` çıktısı).

### 7.3 Çalışma uzayı

| Büyüklük | Değer |
|---|---|
| Omuz-lift ekseninden bilek eksenine maks. uzaklık | $a_2+a_3=0.251$ m |
| Omuz-lift ekseninden TCP'ye maks. uzaklık | $\approx a_2+a_3+\sqrt{d_5^2+t_x^2}=0.4106$ m |
| Pan eksenine maks. yatay TCP uzaklığı | $\approx a_1+0.4106 = 0.44$ m (örneklemede 0.4399 m) |
| TCP yükseklik aralığı (eklem limitleri içinde, montaj yüzeyine göre) | −0.22 … +0.53 m (masa altı kısım fiziksel olarak çarpışmadır) |
| Taban dönüşü | ±110° |

Çalışma uzayı yaklaşık olarak, merkezi omuz-lift ekseninde (z = 0.1166 m) ve yarıçapı ≈ 0.41 m olan bir kürenin ±110°'lik bir dilimidir. Dirsek ve omuz limitleri iç kısımda bir boşluk bırakır.

**Pratik öneri:** Hassas işler için hedefleri ≤ 0.30 m yarıçapta tutun. Burada $\sigma_{\min}$ büyük, tork ihtiyacı düşük ve tekilliklerden uzak kalınır.

---

## 8. Dinamik: Lagrange ve Newton–Euler

### 8.1 Hareket denklemi

```math
\boxed{\tau = M(q)\,\ddot q + C(q,\dot q)\,\dot q + G(q)} \qquad (8.1)
```

### 8.2 Lagrange formülasyonu

Her link $j$ için kütle merkezinin (COM) doğrusal Jacobian'ı $J_{v,c_j}$, açısal Jacobian'ı $J_{\omega,j}$ ve dünya çerçevesindeki ataleti $I_j^w=R_jI_jR_j^T$ olsun. Bu durumda:

```math
\mathcal K=\tfrac12\dot q^T M(q)\dot q,\qquad
M(q)=\sum_j\Big(m_jJ_{v,c_j}^TJ_{v,c_j}+J_{\omega,j}^T\,I_j^w\,J_{\omega,j}\Big) \qquad (8.2)
```

```math
\mathcal P=\sum_j m_j\,g\,z_{c_j}(q),\qquad G(q)=\frac{\partial\mathcal P}{\partial q}=\sum_j J_{v,c_j}^T\begin{bmatrix}0\\0\\m_jg\end{bmatrix} \qquad (8.3)
```

Euler–Lagrange denklemi $\frac{d}{dt}\frac{\partial\mathcal L}{\partial\dot q}-\frac{\partial\mathcal L}{\partial q}=\tau$ uygulanır ($\mathcal L=\mathcal K-\mathcal P$). Coriolis/merkezkaç matrisi Christoffel sembolleriyle elde edilir:

```math
c_{kj}=\sum_{i=1}^{5}\tfrac12\left(\frac{\partial M_{kj}}{\partial q_i}+\frac{\partial M_{ki}}{\partial q_j}-\frac{\partial M_{ij}}{\partial q_k}\right)\dot q_i \qquad (8.4)
```

**Özellikler:**

- $M$ simetrik ve pozitif tanımlıdır.
- $\dot M-2C$ antisimetriktir (pasiflik). Kodda $10^{-11}$ hassasiyetle doğrulandı.
- $G$ yalnızca $q_2,q_3,q_4$'e (ve küçük ofsetler nedeniyle $q_5$'e) bağlıdır. Pan ekseni düşey olduğu için $G_1\equiv0$'dır.

**Yapı (bu robota özgü):**

- Pan ekseni düşeydir. Bu yüzden $M_{11}$, kolun yatay uzanımının karesiyle büyür ($\sum m\thinspace r_\perp^2$).
- Düzlemsel blok ($q_2,q_3,q_4$), klasik 3R yapısındadır. Örneğin $M_{23}\propto a_2\thinspace \ell_{c3}\cos\theta_3+\dots$ biçiminde terimler içerir.
- Pan ile düzlemsel eklemler arasındaki çapraz terimler ($M_{1j}$) ve roll ile diğerleri arasındakiler, yalnızca küçük yanal COM ofsetlerinden gelir ($\sim10^{-6}$).

**Sayısal örnek:** Yatay uzanmış pozda (URDF değerleri, $\text{kg·m}^2$):

```math
M\approx\begin{bmatrix}
0.0299&0&0&0&-0.00009\\
0&0.0241&0.0140&0.0040&0\\
0&0.0140&0.0086&0.0026&0\\
0&0.0040&0.0026&0.0010&0\\
-0.00009&0&0&0&0.00004
\end{bmatrix}
```

### 8.3 Newton–Euler (RNEA) formülasyonu

Bu formülasyonda vektörler dünya çerçevesinde tutulur. $z_i$ eklem ekseni, $o_i$ eklem üzerindeki bir noktadır.

**İleri özyineleme** ($i=1\ldots5$). Taban ivmesi $a_{o_0}=-g$ alınır; yani yerçekimi, tabanın $+g$ ile yukarı ivmelendirilmesi olarak modellenir.

```math
\begin{aligned}
a_{o_i}&=a_{o_{i-1}}+\dot\omega_{i-1}\times(o_i-o_{i-1})+\omega_{i-1}\times\big(\omega_{i-1}\times(o_i-o_{i-1})\big)\\
\omega_i&=\omega_{i-1}+z_i\dot q_i,\qquad
\dot\omega_i=\dot\omega_{i-1}+z_i\ddot q_i+\omega_{i-1}\times z_i\dot q_i\\
a_{c_i}&=a_{o_i}+\dot\omega_i\times r_{c_i}+\omega_i\times(\omega_i\times r_{c_i})
\end{aligned} \qquad (8.5)
```

**Geri özyineleme** ($i=5\ldots1$):

```math
\begin{aligned}
f_i&=f_{i+1}+m_ia_{c_i}\\
n_i&=n_{i+1}+(o_{i+1}-o_i)\times f_{i+1}+r_{c_i}\times m_ia_{c_i}+I_i^w\dot\omega_i+\omega_i\times I_i^w\omega_i\\
\tau_i&=n_i\cdot z_i
\end{aligned} \qquad (8.6)
```

RNEA'nın üç ayrı kullanımı vardır:

- $G(q)=\mathrm{RNEA}(q,0,0)$
- $M$'nin $j$. sütunu $=\mathrm{RNEA}(q,0,e_j)$, yerçekimi 0 alınarak
- $C\dot q=\mathrm{RNEA}(q,\dot q,0)$, yerçekimi 0 alınarak

Kodda Lagrange ve RNEA sonuçları $10^{-12}$ düzeyinde örtüşür. $\tau-(M\ddot q+C\dot q+G)$ farkı $9\times10^{-12}$'dir.

### 8.4 Hızlı mertebe hesabı

Yatay uzanmış pozda ($\ddot q_2=10\ \text{rad/s}^2$) eylemsizlik torku $\approx0.24$ N·m'dir. Bu, yerçekimi torkunun (0.86 N·m) yaklaşık %28'i kadardır. Coriolis ve merkezkaç terimleri tipik hızlarda (≈ 2–3 rad/s) $10^{-3}$ N·m mertebesinde kalır ve **ihmal edilebilir**. SO-101 için baskın terim **$G(q)$**'dur. Basit bir "yerçekimi kompanzasyonu + PD" kontrolü bu yüzden çok etkilidir.

### 8.5 Modelde olmayanlar (VARSAYIM-8)

TheRobotStudio'nun MuJoCo modelindeki (`joints_properties.xml`) STS3215 değerleri şunlardır:

- Yansıyan rotor ataleti (armature) **0.028 kg·m²**
- Viskoz sönüm 0.60 N·m·s/rad
- Kuru sürtünme 0.052 N·m
- Kuvvet sınırı ±3.35 N·m
- ±0.5° boşluk (backlash)

Armature değeri ($J_mN^2$, $N=345$), link kaynaklı $M_{22}\approx0.024$ değerinden **büyüktür**. Yani hızlanma torklarında motorun kendi ataleti baskındır. Kodda `mass_matrix(q, armature=0.028)` ve `rnea(..., armature=0.028)` ile modele eklenebilir. Örnek: $\ddot q_2=10$ rad/s² için eylemsizlik torku 0.24'ten **0.52 N·m**'ye çıkar.

---

## 9. Yerçekimi torkları ve STS3215 kapasitesi

### 9.1 Servo tork değerleri (web'den doğrulandı)

| Sürüm | Kullanım | Stall (locked-rotor) torku | Not |
|---|---|---|---|
| ST-3215-C001, 7.4 V, 1:345 | Standart kit follower, leader L2 | **19.5 kg·cm = 1.912 N·m** @7.4 V | 2.5 A stall, 52 rpm |
| ST-3215-C018 / C047, 12 V, 1:345 | **Pro kit follower F1–F6** | **30 kg·cm = 2.942 N·m** @12 V | 2.7 A stall, 45 rpm, $k_t$≈11 kg·cm/A |
| (12 V nominal/sürekli) | – | 10 kg·cm = 0.981 N·m | **VARSAYIM-7** (ikincil kaynak) |

Kaynaklar: [Waveshare ST3215](https://www.waveshare.com/st3215-servo.htm), [Seeed wiki](https://wiki.seeedstudio.com/lerobot_so100m_new/) (servo/oran tablosu), [Seeed Pro kit sayfası](https://www.seeedstudio.com/SO-ARM101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html). Seeed wiki'ye göre leader kol farklı oranlar kullanır (1:191, 1:345, 1:147) ve her zaman 7.4 V (5 V besleme) ile çalışır.

### 9.2 Kol yatay uzandığında (en kötü statik durum)

Bu pozda $q=(0,\thinspace 76.03°,\thinspace -73.82°,\thinspace -2.21°,\thinspace 0)$ ve TCP, omuz-lift ekseninden yatayda 0.410 m uzaktadır. `gravity_torques(q, payload)` sonuçları [N·m] şöyledir (işaret URDF eksen yönündedir; tutmak için gereken tork):

| TCP yükü | $\tau_{\text{pan}}$ | $\tau_{\text{lift}}$ | $\tau_{\text{elbow}}$ | $\tau_{\text{wrist\_flex}}$ | lift / 12 V stall |
|---|---|---|---|---|---|
| 0 kg | 0 | **−0.864** | −0.453 | −0.117 | %29 |
| 0.1 kg | 0 | −1.266 | −0.741 | −0.273 | %43 |
| 0.2 kg | 0 | −1.668 | −1.030 | −0.429 | %57 |
| 0.3 kg | 0 | −2.071 | −1.318 | −0.586 | %70 |

**El hesabıyla sağlama:** Omuzdan itibaren kütle × moment kolu toplamı yaklaşık şöyledir: üst kol 0.103·0.06, ön kol 0.104·0.17, bilek 0.079·0.27, gripper+çene 0.099·0.33. Toplam ≈ 0.078 kg·m, bu da ≈ 0.77 N·m eder. Model 0.86 N·m verir ve bu mertebeyle tutarlıdır.

q = 0 (Γ) pozunda omuz torku yalnızca 0.538 N·m'dir, çünkü üst kol neredeyse diktir. 5000 rastgele konfigürasyon içinde en büyük $|G|$ değerleri (0.864, 0.453, 0.117) N·m ile yatay uzanmış pozda ortaya çıkar.

### 9.3 Taşıma kapasitesi (omuz-lift belirleyicidir, yatay uzanmış pozda)

| Tork sınırı | TCP'de tutulabilecek maks. statik yük |
|---|---|
| 12 V stall 2.942 N·m | ≈ 0.52 kg (anlık; motor ısınır, sürekli tutulamaz) |
| 7.4 V stall 1.912 N·m | ≈ 0.26 kg |
| 12 V "nominal" 0.981 N·m (VARSAYIM-7) | ≈ 0.03 kg |

**Mühendislik yorumu:**

- Pro kitteki 12 V servolar, 7.4 V sürüme göre ≈ %54 daha fazla tork verir.
- Yine de kol **tam yatay uzanmış** halde sürekli çalışmaya uygun değildir, çünkü kolun kendi ağırlığı bile nominal torkun ≈ %88'ini kullanır.
- Yük taşırken TCP'yi gövdeye yakın tutun (yarıçap ≤ 0.25–0.30 m) ve üstten kavrama pozlarını tercih edin. Bu pozlarda omuz torku 0.3–0.5 N·m mertebesine iner.
- Pratik yük hedefi **≤ 200–250 g** olmalıdır.
- MuJoCo modelindeki ±3.35 N·m kuvvet sınırı, 12 V stall değerine yakındır.

---

## 10. Kod–denklem eşlemesi ve self-test sonuçları

| Denklem / kavram | `so101_kinematik.py` |
|---|---|
| URDF zinciri (referans) | `urdf_fk_all`, `urdf_fk` |
| DH tablosu, (4.1), (5.1) | `DH`, `T_BASE`, `T_TOOL`, `dh_A`, `fk`, `fk_frames` |
| Modified DH | `MDH`, `fk_mdh` |
| q ↔ θ | `q_to_theta`, `theta_to_q` |
| LeRobot ↔ q | `lerobot_deg_to_q`, `q_to_lerobot_deg`, `lerobot_m100_to_deg` |
| (5.6) pitch | `tool_pitch` |
| (6.1)–(6.4) analitik IK | `ik_analytic` |
| (6.5) DLS | `ik_dls(mode='pos' / 'pose5' / 'full')` |
| (7.1) Jacobian | `jacobian`, `jacobian_urdf_point` |
| (8.2) M | `mass_matrix` |
| (8.4) C | `coriolis_matrix` |
| (8.3) G | `gravity_torques` |
| (8.5)–(8.6) RNEA | `rnea` |

**Self-test** (`python matematik\so101_kinematik.py`, gerçekten çalıştırıldı, tümü GEÇTİ):

```
URDF sabitleri dosyayla birebir aynı: True
[1] DH FK vs URDF zinciri (1000 rastgele q): max |Δp| = 3.7e-16 m, max |ΔR| = 7.6e-16   (eşik 1e-9)
    Modified DH vs standart DH: 1.1e-16 ; ham URDF sayılarıyla (VARSAYIM-1) fark: 3.9 µm
[2] Jacobian vs sonlu fark: 3.3e-09
[3] Analitik IK gidiş-dönüş: 300/300, FK(IK) hatası 1.1e-15
[4] DLS IK: 100/100 başarı; pose5 örneği 10 iterasyon
[5] |G_rnea−G_jac| 1e-16, |M_rnea−M_lag| 7e-18, |τ−(Mq̈+Cq̇+G)| 9e-12, |(Ṁ−2C)+(Ṁ−2C)ᵀ| 2e-11
```

**Kullanım örneği:**

```python
import numpy as np, so101_kinematik as k
q = k.lerobot_deg_to_q([0, -20, 30, 60, 0])            # LeRobot derece -> rad
T = k.fk(q)                                              # 4x4, base_link, metre
sols = k.ik_analytic(np.array([0.25, 0.0, 0.05]), pitch=np.radians(-90), roll=0.0)
q_cmd_deg = k.q_to_lerobot_deg(sols[0][0])               # LeRobot'a gönderilecek derece
tau_g = k.gravity_torques(q, payload=0.1)                # N·m, yerçekimi ileri besleme
```
