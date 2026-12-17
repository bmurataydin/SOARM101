# 06 — Komutlar Referansı (PowerShell)

Tüm komutlar `conda activate lerobot` yapılmış bir PowerShell penceresinde çalıştırılır.

**Bu rehberdeki örnek değerler** (kendinizinkilerle değiştirin):

| Değişken | Örnek | Açıklama |
|---|---|---|
| Leader portu | `COM3` | `lerobot-find-port` ile bulunur |
| Follower portu | `COM4` | |
| Leader id | `lider_kol` | Kalibrasyon dosyasının adı |
| Follower id | `takipci_kol` | |
| HF kullanıcı adı | `kullaniciadi` | `hf auth whoami` çıktısı |

---

## 1. PowerShell yazım kuralları (Linux örneklerini çevirirken)

| Linux/macOS (resmi dokümanda) | Windows PowerShell'de |
|---|---|
| Satır sonunda `\` | Satır sonunda **`` ` ``** (ters tırnak) — ardında boşluk olmamalı. Ya da komutu **tek satıra** yazın. |
| `--robot.port=/dev/ttyACM0` | `--robot.port=COM4` |
| `${HF_USER}/veri` | Kullanıcı adınızı doğrudan yazın: `kullaniciadi/veri` (veya `"$env:HF_USER/veri"`) |
| `HF_USER=$(hf auth whoami ...)` | `$env:HF_USER = "kullaniciadi"` |
| `~/.cache/huggingface/lerobot` | `$HOME\.cache\huggingface\lerobot` |
| `ls`, `rm -r` | `Get-ChildItem`, `Remove-Item -Recurse` |
| `pip install 'lerobot[feetech]'` | `pip install "lerobot[feetech]"` (çift tırnak) |
| `--rename_map='{"a": "b"}'` | **Windows PowerShell 5.1**'de iç tırnakları kaçırın: `--rename_map='{\"a\": \"b\"}'`. PowerShell 7.3+ genelde olduğu gibi kabul eder. (**DOĞRULANMADI — davranış PowerShell sürümüne bağlı**) |

`--robot.cameras="{ ... }"` ifadesi PowerShell'de **çift tırnak içinde** olduğu gibi çalışır (içinde `$` olmadığı için).

---

## 2. Kurulum ve bilgi komutları

| Komut | Ne yapar |
|---|---|
| `conda create -y -n lerobot python=3.12` | Python 3.12 ortamı oluşturur |
| `conda activate lerobot` | Ortamı açar (her yeni terminalde) |
| `conda install -y ffmpeg -c conda-forge` | ffmpeg kurar |
| `git clone https://github.com/huggingface/lerobot.git` | LeRobot kaynak kodu |
| `pip install -e ".[feetech,core_scripts]"` | LeRobot + Feetech + kayıt araçları (lerobot klasöründe) |
| `pip install -e ".[training]"` / `".[smolvla]"` | Eğitim / SmolVLA bağımlılıkları |
| `lerobot-info` | Sürüm ve ortam bilgisi (hata bildirirken eklenir) |
| `lerobot-dataset-viz` | Kaydedilmiş veri setini görselleştirir |
| `lerobot-find-joint-limits` | Eklem sınırlarını bulmaya yardımcı araç |
| `lerobot-edit-dataset` | Veri seti düzenleme (bölüm silme vb.) |
| `lerobot-eval` | Simülasyonda politika değerlendirme |
| `<komut> --help` | Her `lerobot-*` komutunun tüm parametrelerini listeler |

---

## 3. Donanım komutları

| Amaç | Komut | Önemli parametreler |
|---|---|---|
| Port bulma | `lerobot-find-port` | Sorulunca bir kolun USB'sini çıkarıp Enter |
| Kamera bulma | `lerobot-find-cameras opencv` | Görüntüleri `outputs\captured_images`'a kaydeder |
| Motor ID (follower) | `lerobot-setup-motors --robot.type=so101_follower --robot.port=COM4` | Assembled kitte genelde gerekmez |
| Motor ID (leader) | `lerobot-setup-motors --teleop.type=so101_leader --teleop.port=COM3` | |
| Kalibrasyon (follower) | `lerobot-calibrate --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol` | 12V takılı |
| Kalibrasyon (leader) | `lerobot-calibrate --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol` | 5V takılı |
| Teleoperasyon | `lerobot-teleoperate --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol` | `--fps`, `--display_data=true`, `--teleop_time_s`, `--robot.cameras=...` |

### Ortak parametreler

| Parametre | Örnek | Anlamı |
|---|---|---|
| `--robot.type` | `so101_follower` | Robot tipi |
| `--robot.port` | `COM4` | Follower'ın COM portu |
| `--robot.id` | `takipci_kol` | Kalibrasyon adı (her yerde aynı) |
| `--robot.cameras` | `"{ top: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}}"` | Kamera(lar) |
| `--robot.max_relative_target` | `10` | Tek adımda en büyük hareket (güvenlik) |
| `--robot.disable_torque_on_disconnect` | `false` | Kapanınca tork açık kalsın |
| `--teleop.type` | `so101_leader` | Kumanda tipi |
| `--teleop.port` | `COM3` | Leader portu |
| `--teleop.id` | `lider_kol` | Leader kalibrasyon adı |
| `--display_data` | `true` | Rerun ile canlı görselleştirme |

---

## 4. Veri, eğitim ve çalıştırma komutları

| Amaç | Komut (tek satır) |
|---|---|
| HF girişi | `hf auth login` |
| Kullanıcı adı | `hf auth whoami` |
| Veri kaydı | `lerobot-record --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --robot.cameras="{ wrist: {type: opencv, index_or_path: 1, width: 640, height: 480, fps: 30}, top: {type: opencv, index_or_path: 2, width: 640, height: 480, fps: 30}}" --teleop.type=so101_leader --teleop.port=COM3 --teleop.id=lider_kol --display_data=true --dataset.repo_id=kullaniciadi/so101_kup --dataset.num_episodes=10 --dataset.single_task="Kirmizi kupu al ve kaseye koy" --dataset.episode_time_s=30 --dataset.reset_time_s=15` |
| Kaydı tekrar oynat | `lerobot-replay --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --dataset.repo_id=kullaniciadi/so101_kup_YYYYMMDD_HHMMSS --dataset.episode=0` |
| ACT eğitimi | `lerobot-train --dataset.repo_id=kullaniciadi/so101_kup_YYYYMMDD_HHMMSS --policy.type=act --output_dir=outputs/train/act_so101_kup --job_name=act_so101_kup --policy.device=cuda --policy.repo_id=kullaniciadi/act_so101_kup --steps=20000` |
| Eğitime devam | `lerobot-train --config_path=outputs/train/act_so101_kup/checkpoints/last/pretrained_model/train_config.json --resume=true` |
| Politikayı çalıştır (yeni sürümler) | `lerobot-rollout --strategy.type=base --policy.path=kullaniciadi/act_so101_kup --robot.type=so101_follower --robot.port=COM4 --robot.id=takipci_kol --robot.cameras="{...kayıttakiyle aynı...}" --task="Kirmizi kupu al ve kaseye koy" --duration=60` |
| Politikayı çalıştır (v0.5.x ve öncesi) | `lerobot-record ... --dataset.repo_id=kullaniciadi/eval_so101_kup --policy.path=kullaniciadi/act_so101_kup` (teleop parametreleri olmadan) |
| Veri setini yükle | `hf upload kullaniciadi/so101_kup_YYYYMMDD_HHMMSS "$HOME\.cache\huggingface\lerobot\kullaniciadi\so101_kup_YYYYMMDD_HHMMSS" --repo-type dataset` |
| Modeli yükle | `hf upload kullaniciadi/act_so101_kup outputs/train/act_so101_kup/checkpoints/last/pretrained_model` |

### `lerobot-record` parametreleri

| Parametre | Varsayılan | Anlamı |
|---|---|---|
| `--dataset.repo_id` | — | `kullanici/veri_adi`; sonuna otomatik tarih-saat eklenir |
| `--dataset.no_stamp=true` | false | Tarih-saat eklenmesin |
| `--dataset.num_episodes` | 50 | Kaç bölüm (episode) kaydedilecek |
| `--dataset.episode_time_s` | 60 | Bir bölümün süresi (sn) |
| `--dataset.reset_time_s` | 60 | Bölümler arası sahneyi düzeltme süresi (sn) |
| `--dataset.single_task` | — | Görevin metin açıklaması (SmolVLA için önemli) |
| `--dataset.push_to_hub` | true | Bitince Hugging Face'e yüklensin mi |
| `--dataset.fps` | 30 | Kayıt frekansı — **parametre adı ve varsayılan DOĞRULANMADI** (dokümanda "--dataset.fps'e göre" geçiyor) |
| `--resume=true` | false | Yarım kalan kayda devam (tam repo adı + `--dataset.root` gerekli) |
| `--display_data=true` | false | Rerun görselleştirme |

### Kayıt sırasında klavye

| Tuş | İşlev |
|---|---|
| **→** (Sağ ok) veya `n` | Bölümü erken bitir / sonrakine geç |
| **←** (Sol ok) veya `r` | Bölümü iptal et, yeniden kaydet |
| **Esc** veya `q` | Kaydı durdur, videoları kodla, yükle |

### `lerobot-train` parametreleri

| Parametre | Örnek | Anlamı |
|---|---|---|
| `--policy.type` | `act`, `diffusion`, `smolvla`, `pi0` ... | Sıfırdan eğitilecek politika tipi |
| `--policy.path` | `lerobot/smolvla_base` | Önceden eğitilmiş modelden ince ayar |
| `--policy.device` | `cuda` / `cpu` | Eğitim donanımı |
| `--policy.repo_id` | `kullaniciadi/model` | Modelin yükleneceği HF deposu |
| `--policy.push_to_hub` | `false` | Yükleme yapılmasın |
| `--steps` | `20000` | Eğitim adımı (varsayılan 100 000) |
| `--batch_size` | `8` | Grup boyutu (GPU belleğine göre) |
| `--output_dir` | `outputs/train/...` | Kontrol noktalarının (checkpoint) yeri |
| `--job.target` | `a10g-small` | Hugging Face Jobs bulutunda eğit (ücretli) |
| `--trackio.enable` | `false` | Deney takibini kapat |

---

## 5. Kullanışlı PowerShell komutları

```powershell
# COM portları listele
Get-PnpDevice -Class Ports -PresentOnly | Select-Object FriendlyName, Status

# Kalibrasyon dosyalarını göster
Get-ChildItem -Recurse "$HOME\.cache\huggingface\lerobot\calibration"

# Yerel veri setlerini göster
Get-ChildItem "$HOME\.cache\huggingface\lerobot"

# HF kullanıcı adını oturum boyunca değişkene koy
$env:HF_USER = "kullaniciadi"
```

---

## Kaynaklar

* LeRobot komut özeti (cheat sheet): https://huggingface.co/docs/lerobot/cheat-sheet
* LeRobot taklit öğrenme (record, replay, train, rollout, klavye kısayolları): https://huggingface.co/docs/lerobot/il_robots
* LeRobot SO-101: https://huggingface.co/docs/lerobot/so101
* LeRobot kurulum (extras): https://huggingface.co/docs/lerobot/installation
* Windows PowerShell'de ters tırnak ile satır devamı ve `$env:` kullanımı (topluluk yazısı): https://zenn.dev/komination/articles/464cb07be1b77f
* LeRobot `pyproject.toml` (komut listesi, `requires-python >=3.12`): https://github.com/huggingface/lerobot/blob/main/pyproject.toml
* **DOĞRULANMADI:** `--dataset.fps` varsayılanı; PowerShell 5.1'de JSON tırnak kaçırma davranışı (kendi sisteminizde `--help` ve küçük denemeyle kontrol edin).
