# SO-ARM101 (Seeed Studio SO-101 Pro Kit) — Türkçe Proje Klasörü

Bu depo, **SO-ARM101 Low Cost AI Arm (assembled, Pro kit)** robot kolunu sıfırdan öğrenmek ve
kontrol etmek için hazırlanmış rehberleri, Python kodlarını ve matematiksel modeli içerir.

> **Önce buradan başlayın:** [rehber/00_BASLA_BURADAN.md](rehber/00_BASLA_BURADAN.md)

## Klasör yapısı

| Klasör | İçerik |
|---|---|
| [`rehber/`](rehber/) | Adım adım kullanım rehberi: donanım, PC bağlantısı, kurulum, kalibrasyon, leader kol ile kontrol, komutlar, yapay zeka (veri kaydı/eğitim), sorun giderme, sözlük |
| [`kod/`](kod/) | Python kontrol kodları (LeRobot tabanlı): port bulma, eklem okuma, tek eklem hareketi, leader→follower teleop, ileri kinematik, kartezyen (IK) hareket, kayıt/oynatma, gripper. `--sim` ile robotsuz da çalışır |
| [`matematik/`](matematik/) | DH parametreleri, ileri/ters kinematik, Jacobian, tekillikler, Lagrange ve Newton-Euler dinamiği ([MD](matematik/KINEMATIK_VE_DINAMIK.md) + [PDF](matematik/KINEMATIK_VE_DINAMIK.pdf)) ve numpy referans kodu |

## Hızlı özet

- **Leader kol** (kumanda): 5V adaptör, elle hareket ettirilir. **Follower kol** (robot): Pro kitte **12V** adaptör.
  Adaptörleri **karıştırmayın**.
- Yazılım: [LeRobot](https://github.com/huggingface/lerobot), Python 3.12 (conda/Miniforge ortamı önerilir).
- Temel komutlar: `lerobot-find-port` → `lerobot-calibrate` → `lerobot-teleoperate`.
  Ayrıntı: [rehber/06_KOMUTLAR_REFERANSI.md](rehber/06_KOMUTLAR_REFERANSI.md)
- Robot kimlikleri (id) bu projede: follower `takipci_kol`, leader `lider_kol`. Port ayarları: [`kod/config.py`](kod/config.py)

## Doğrulama durumu

- Ölçüler, resmi URDF'den alınmıştır (TheRobotStudio/SO-ARM100, `Simulation/SO101/so101_new_calib.urdf`).
- `matematik/` (DH tabanlı) ve `kod/` (URDF tabanlı) kinematik modelleri birbirinden bağımsız yazıldı ve
  çapraz kontrol edildi (fark < 3 µm; fark, URDF'deki 1.5708 ≈ π/2 yuvarlamasından kaynaklanır).
- Kodlar **gerçek robotta henüz denenmedi**; sadece simülasyon modunda test edildi. Gerçek kolda ilk denemeleri
  düşük hızla, kolu destekleyerek yapın. "DOĞRULA"/"DOĞRULANMADI"/"VARSAYIM" notlarına dikkat edin.
