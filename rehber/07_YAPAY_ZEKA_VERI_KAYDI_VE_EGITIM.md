# 07 — Yapay Zeka: Kamera, Veri Kaydı, Eğitim ve Çalıştırma

Bu bölümde robota bir görevi **gösterek öğretmeyi** (taklit öğrenme / imitation learning) öğreneceksiniz:

```
 1. KAMERA KUR  →  2. GÖSTERİ KAYDET  →  3. MODEL EĞİT  →  4. ROBOTTA ÇALIŞTIR
   (sabit, iyi ışık)  (leader ile 50 bölüm)   (ACT / SmolVLA)    (follower tek başına)
```

Ön koşullar: Kalibrasyon tamam ([04](04_KALIBRASYON_VE_MOTOR_ID.md)), teleop sorunsuz ([05](05_LEADER_KOL_ILE_KONTROL.md)), Hugging Face'e giriş yapıldı (`hf auth login`, bkz. [03](03_YAZILIM_KURULUMU.md)).

Örnek değerler: Follower `COM4` / `takipci_kol`, Leader `COM3` / `lider_kol`, HF kullanıcı adı `kullaniciadi`.

---

## 1. Kameralar

### 1.1 Kaç kamera, nereye?

| Kamera | Adı (önerilen) | Yeri | Ne sağlar |
|---|---|---|---|
| Bilek kamerası (kitteki küçük USB kamera) | `wrist` | Follower gripper'ının üstü | Yakın plan kavrama |
| Sahne kamerası (herhangi bir 720p+ web kamerası) | `top` veya `front` | Masanın üstünde/önünde **sabit** bir ayakta | Nesnenin ve hedefin yeri |

* Seeed: İki kamera kullanacaksanız mümkünse **farklı üreticilerin** kameralarını seçin (aynı model iki kamera USB yolunda karışabiliyor).
* **Kameraları sabitleyin.** Kayıt ile çalıştırma arasında kamera yerini **değiştirmeyin**. Titreyen/oynayan kamerayla toplanan verinin başarıyı ciddi düşürdüğü bildirilmiştir.
* **Işık:** Dağınık, sabit ışık; doğrudan güneş, yansıma ve hareketli gölgeden kaçının.
* **Çözünürlük:** 640×480, 30 fps çoğu görev için yeterli (daha yüksek = daha yavaş kayıt ve eğitim).
* **Altın test:** Görevi **yalnızca kamera görüntülerine bakarak** siz yapabiliyor musunuz? Yapamıyorsanız model de yapamaz.

### 1.2 Kamera numarasını bulma

```powershell
lerobot-find-cameras opencv
```

Görüntüler `outputs\captured_images` klasörüne kaydedilir. Bakın, hangi `Id` hangi kamera, not edin. (Numara USB yuvası değişince veya yeniden başlatınca değişebilir.)

### 1.3 Kamera yapılandırma söz dizimi

```
--robot.cameras="{ wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}, top: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}}"
```

> Kamera **adları** (`wrist`, `top`) veri setinde `observation.images.wrist` gibi anahtarlara dönüşür. Eğitilen model **aynı adları ve çözünürlüğü** bekler → kayıt, eğitim ve çalıştırmada **aynı `--robot.cameras` değerini** kullanın.

---

## 2. Veri kaydı (`lerobot-record`)

### 2.1 İlk deneme: 2 bölüm, yüklemesiz

```powershell
lerobot-record `
    --robot.type=so101_follower `
    --robot.port=COM4 `
    --robot.id=takipci_kol `
    --robot.cameras="{ wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}, top: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}}" `
    --teleop.type=so101_leader `
    --teleop.port=COM3 `
    --teleop.id=lider_kol `
    --display_data=true `
    --dataset.repo_id=kullaniciadi/so101_deneme `
    --dataset.num_episodes=2 `
    --dataset.single_task="Pick up the red cube and place it in the bowl" `
    --dataset.episode_time_s=20 `
    --dataset.reset_time_s=10 `
    --dataset.push_to_hub=false
```

* `--dataset.single_task`: Görevin cümlesi. SmolVLA gibi dil kullanan modeller bunu okur; **İngilizce** yazmanız önerilir (önceden eğitilmiş modeller İngilizce talimatlarla eğitildi).
* LeRobot, repo adının sonuna **tarih-saat** ekler: `so101_deneme_20261217_143012`. Tam adı görmek için:

```powershell
Get-ChildItem "$HOME\.cache\huggingface\lerobot\kullaniciadi"
```

### 2.2 Kayıt akışı

1. **Kayıt** (episode_time_s): Leader ile görevi yapın.
2. **Reset** (reset_time_s): Nesneyi başlangıç yerine geri koyun, kolu başlangıç pozuna alın.
3. Tekrar.

| Tuş | İşlev |
|---|---|
| **→** veya `n` | Bu bölümü/reset'i erken bitir, sonrakine geç |
| **←** veya `r` | Bu bölümü sil, yeniden kaydet |
| **Esc** veya `q` | Tümünü durdur, videoları kodla (ve yükle) |

> Klavye kısayolları Windows masaüstünde çalışır; terminal penceresi odakta olsun.

### 2.3 Gerçek veri seti: ≥ 50 bölüm

LeRobot önerisi: **en az 50 bölüm**, örneğin nesne **5 farklı konumda × 10'ar bölüm**. SmolVLA ekibi 25 bölümün yetersiz kaldığını bildiriyor.

İpuçları:
* Her bölümde **aynı strateji** ile kavrayın (önce yaklaş, sonra aç, in, kapat, kaldır…).
* Başta çeşitliliği az tutun; başarılı olunca konumu/nesneyi çeşitlendirin.
* Hatalı bölümü hemen **←** ile silin.
* Bitince ekrandaki "Cadence" özetine bakın: hedef 30 Hz yerine ~25 Hz çıkıyorsa (yavaş bilgisayar/kamera) çözünürlüğü veya kamera sayısını düşürün.

### 2.4 Hugging Face'e yükleme

`--dataset.push_to_hub` varsayılan olarak **true**'dur; kayıt bitince otomatik yüklenir. Sonradan elle yüklemek için:

```powershell
hf upload kullaniciadi/so101_kup_YYYYMMDD_HHMMSS "$HOME\.cache\huggingface\lerobot\kullaniciadi\so101_kup_YYYYMMDD_HHMMSS" --repo-type dataset
```

Veri setini tarayıcıda görüntülemek: https://huggingface.co/spaces/lerobot/visualize_dataset (repo adını girin).

> Gizlilik: Kameralar odanızı ve yüzünüzü kaydedebilir. Yüklemeden önce görüntüleri kontrol edin; gerekirse depoyu HF'de **private** yapın.

### 2.5 Bir bölümü robotta tekrar oynatma

```powershell
lerobot-replay --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --dataset.repo_id=kullaniciadi/so101_kup_YYYYMMDD_HHMMSS --dataset.episode=0
```

---

## 3. Politika eğitimi (`lerobot-train`)

### 3.1 Hangi politika?

| Politika | Ne zaman | Donanım |
|---|---|---|
| **ACT** (Action Chunking Transformer) | **İlk tercih.** Tek görev, 50 bölüm, hızlı ve güvenilir | Orta düzey NVIDIA GPU; CPU'da çok yavaş |
| **SmolVLA** (450M parametre, görsel-dil-eylem) | Dil talimatlı, birden çok görev; önceden eğitilmiş `lerobot/smolvla_base`'den ince ayar | Güçlü GPU (resmi örnek: 20k adım ≈ 4 saat, A100) |
| Diffusion, Pi0, Pi0.5, GR00T … | İleri seviye | Çok güçlü GPU |

### 3.2 ACT eğitimi

```powershell
pip install -e ".[training]"     # bir kere (lerobot klasöründe)

lerobot-train `
    --dataset.repo_id=kullaniciadi/so101_kup_YYYYMMDD_HHMMSS `
    --policy.type=act `
    --output_dir=outputs/train/act_so101_kup `
    --job_name=act_so101_kup `
    --policy.device=cuda `
    --policy.repo_id=kullaniciadi/act_so101_kup `
    --steps=20000
```

* `--steps` verilmezse varsayılan **100 000** adımdır; küçük veri setleri için genelde fazladır.
* Kontrol noktaları: `outputs\train\act_so101_kup\checkpoints\`.
* GPU yoksa `--policy.device=cpu` çalışır ama çok yavaştır.
* Yarıda kalırsa:

```powershell
lerobot-train --config_path=outputs/train/act_so101_kup/checkpoints/last/pretrained_model/train_config.json --resume=true
```

### 3.3 GPU'nuz yoksa

* **Google Colab**: LeRobot'un ACT ve SmolVLA eğitim defterleri var (https://huggingface.co/docs/lerobot/notebooks).
* **Hugging Face Jobs** (ücretli, saniye başı): komuta `--job.target=a10g-small` ekleyin; donanım listesi: `hf jobs hardware`.

### 3.4 SmolVLA ince ayarı

```powershell
pip install -e ".[smolvla]"

lerobot-train `
    --policy.path=lerobot/smolvla_base `
    --dataset.repo_id=kullaniciadi/so101_kup_YYYYMMDD_HHMMSS `
    --policy.repo_id=kullaniciadi/smolvla_so101_kup `
    --rename_map='{\"observation.images.top\": \"observation.images.camera1\", \"observation.images.wrist\": \"observation.images.camera2\"}' `
    --batch_size=64 `
    --steps=20000 `
    --output_dir=outputs/train/smolvla_so101_kup `
    --job_name=smolvla_so101_kup `
    --policy.device=cuda
```

* `--rename_map`: Sizin kamera adlarınızı `smolvla_base`'in beklediği `camera1`, `camera2` adlarına eşler; yoksa "feature mismatch" hatası alınır.
* Yukarıdaki `\"` kaçışları **Windows PowerShell 5.1** içindir. PowerShell 7.3+ kullanıyorsanız orijinal biçim çalışır: `--rename_map='{"observation.images.top": "observation.images.camera1", ...}'` (**DOĞRULANMADI** — hata alırsanız diğer biçimi deneyin).
* GPU belleği yetmezse `--batch_size`'ı düşürün (ör. 16, 8).

---

## 4. Eğitilmiş modeli robotta çalıştırma

> ⚠️ **İlk çalıştırmada:** Elinizi adaptör fişinde veya `Ctrl+C`'de tutun. Model beklenmedik hareket edebilir. Masada kırılacak eşya bırakmayın.

### 4.1 Güncel LeRobot: `lerobot-rollout`

```powershell
lerobot-rollout `
    --strategy.type=base `
    --policy.path=kullaniciadi/act_so101_kup `
    --robot.type=so101_follower `
    --robot.port=COM4 `
    --robot.id=takipci_kol `
    --robot.cameras="{ wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}, top: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}}" `
    --task="Pick up the red cube and place it in the bowl" `
    --duration=60
```

* `--robot.id`, kamera ayarı ve görev cümlesi **kayıttakiyle aynı** olmalı.
* `--policy.path` yerel klasör de olabilir: `outputs/train/act_so101_kup/checkpoints/last/pretrained_model`.
* SmolVLA için eğitimde kullandığınız `--rename_map`'i buraya da ekleyin.
* Değerlendirme bölümleri kaydetmek için `--strategy.type=episodic` veya `sentry` (bkz. https://huggingface.co/docs/lerobot/inference).

### 4.2 Eski LeRobot (v0.5.x ve öncesi): `lerobot-record` + `--policy.path`

```powershell
lerobot-record --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --robot.cameras="{...kayıttakiyle aynı...}" --dataset.repo_id=kullaniciadi/eval_so101_kup --dataset.single_task="Pick up the red cube and place it in the bowl" --dataset.num_episodes=5 --policy.path=kullaniciadi/act_so101_kup
```

Hangi sürümde olduğunuzu `lerobot-info` veya `pip show lerobot` ile görebilirsiniz; `lerobot-rollout --help` çalışıyorsa 4.1'i kullanın.

---

## 5. Başarı için kontrol listesi

- [ ] Kameralar sabit, ışık sabit, kayıt ve çalıştırmada aynı
- [ ] `--robot.id` ve `--robot.cameras` her adımda aynı
- [ ] ≥ 50 temiz bölüm, tutarlı strateji
- [ ] Cadence ≈ hedef fps
- [ ] Eğitim kaybı (loss) düşüyor; önce 20k adım deneyin
- [ ] İlk çalıştırmada düşük riskli ortam

---

## Kaynaklar

* LeRobot gerçek robotla taklit öğrenme (record/replay/train/rollout, klavye, ipuçları): https://huggingface.co/docs/lerobot/il_robots
* LeRobot kameralar (find-cameras, yerleşim ve ışık): https://huggingface.co/docs/lerobot/cameras
* LeRobot SmolVLA (ince ayar, rename_map, ~50 bölüm, A100'de ~4 saat): https://huggingface.co/docs/lerobot/smolvla
* LeRobot komut özeti (v0.5.x'te `lerobot-rollout` yok notu): https://huggingface.co/docs/lerobot/cheat-sheet
* LeRobot politika çalıştırma stratejileri: https://huggingface.co/docs/lerobot/inference
* Seeed ürün SSS (farklı üretici kamera önerisi, 720p+): https://www.seeedstudio.com/SO-ARM101-Low-Cost-AI-Arm-Kit-Pro-p-6427.html
* Kamera titreşiminin başarıya etkisi (topluluk): https://zenn.dev/komination/articles/464cb07be1b77f
* **DOĞRULANMADI:** PowerShell 5.1/7.x'te `--rename_map` JSON tırnak davranışı; v0.5.x `lerobot-record --policy.path` örneğinin tam parametre seti (eski dokümana bakın: https://huggingface.co/docs/lerobot/v0.5.1/en/il_robots).
