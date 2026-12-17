# 03 — Yazılım Kurulumu (Windows 11)

Hedef: Python ortamını kurmak, LeRobot'u Feetech servo desteğiyle yüklemek ve kurulumun çalıştığını doğrulamak.

**Özet:** Git + Miniforge (veya Miniconda) → `conda create -n lerobot python=3.12` → `conda install ffmpeg` → `git clone lerobot` → `pip install -e ".[feetech,core_scripts]"`.

> **Python sürümü:** Güncel LeRobot **Python 3.12 veya üstünü** istiyor (`requires-python >= 3.12`). Eski rehberlerde geçen Python 3.10 artık geçerli değil.

---

## 1. Git'i kurun

PowerShell'i açın (Başlat → "PowerShell"):

```powershell
winget install --id Git.Git -e
```

Kurulumdan sonra PowerShell'i **kapatıp yeniden açın**, sonra deneyin: `git --version`

---

## 2. Miniforge (önerilen) veya Miniconda kurun

LeRobot'un resmi kurulum sayfası artık **Miniforge** öneriyor (conda-forge kanalını varsayılan kullanan, ücretsiz conda dağıtımı). Miniconda da çalışır.

**Seçenek A — Miniforge (önerilen):**

```powershell
winget install --id CondaForge.Miniforge3 -e
```
(veya https://conda-forge.org/download/ adresinden `Miniforge3-Windows-x86_64.exe` indirip kurun.)

**Seçenek B — Miniconda:**

```powershell
winget install --id Anaconda.Miniconda3 -e
```

> Kurulum sırasında "Add to PATH" seçeneğini işaretlemeniz **gerekmez**. Kurulumdan sonra Başlat menüsünde **"Miniforge Prompt"** (veya "Anaconda Prompt") çıkar. Bu rehberdeki komutları orada çalıştırabilirsiniz.

### PowerShell'de `conda` kullanmak için (bir kerelik)

Miniforge Prompt'u açın ve şunu çalıştırın:

```powershell
conda init powershell
```

PowerShell'i yeniden açın. Eğer "betik çalıştırma devre dışı" hatası alırsanız (yalnızca kendi kullanıcınız için):

```powershell
Set-ExecutionPolicy -Scope CurrentUser RemoteSigned
```

(Bu, sisteminizin betik çalıştırma politikasını değiştirir; emin değilseniz bu adımı atlayıp her zaman "Miniforge Prompt" kullanın.)

---

## 3. LeRobot ortamını oluşturun

```powershell
conda create -y -n lerobot python=3.12
conda activate lerobot
```

> **Her yeni terminal açtığınızda** `conda activate lerobot` yazmalısınız. Komut satırının başında `(lerobot)` yazısını görmelisiniz.

### ffmpeg (video kodlama/çözme için gerekli)

```powershell
conda install -y ffmpeg -c conda-forge
```

Sorun çıkarsa (ör. `No valid stream found in input file` hatası) sabit sürüm:

```powershell
conda install -y ffmpeg=7.1.1 -c conda-forge
```

---

## 4. LeRobot'u indirin ve kurun

Çalışma klasörünüze gidin (ör. masaüstündeki proje klasörü):

```powershell
cd $HOME\Desktop\SO-ARM101
git clone https://github.com/huggingface/lerobot.git
cd lerobot
```

Kurulum (kaynak koddan, "düzenlenebilir" mod):

```powershell
pip install -e ".[feetech,core_scripts]"
```

* `feetech` → STS3215 servolarla konuşmak için gerekli (**zorunlu**).
* `core_scripts` → `lerobot-record`, `lerobot-replay`, `lerobot-calibrate` gibi komutlar için veri seti + donanım + görselleştirme (rerun) paketleri.

Eğitim de yapacaksanız (bölüm 07):

```powershell
pip install -e ".[training]"
pip install -e ".[smolvla]"     # SmolVLA kullanacaksanız
```

**Alternatif — PyPI'dan (kaynak kodu indirmeden):**

```powershell
pip install "lerobot[feetech,core_scripts]"
```

> PowerShell'de köşeli parantezli paket adlarını **çift tırnak** içinde yazın.
> Kaynak koddan kurulum (git clone) önerilir: örnek scriptler ve en güncel düzeltmeler orada.

### LeRobot'u güncellemek

```powershell
cd $HOME\Desktop\SO-ARM101\lerobot
git pull
pip install -e ".[feetech,core_scripts]"
```

---

## 5. Kurulumu doğrulama

Hepsi `(lerobot)` ortamı açıkken:

```powershell
python --version                       # Python 3.12.x olmalı
python -c "import lerobot; print('lerobot', lerobot.__version__)"
python -c "import scservo_sdk" 2>$null; if ($?) { 'scservo_sdk OK' } else { 'scservo_sdk yok (yeni surumlerde normal olabilir)' }
python -c "import serial; print('pyserial', serial.__version__)"
python -c "import torch; print('torch', torch.__version__, 'CUDA:', torch.cuda.is_available())"
ffmpeg -version
lerobot-find-port --help
lerobot-calibrate --help
```

Beklenen: hata yok, `lerobot-*` komutları yardım metnini gösteriyor.

> Not: LeRobot dokümanı Feetech motorlarıyla haberleşmenin `rustypot` kütüphanesi üzerinden yapıldığını belirtiyor; eski sürümler `feetech-servo-sdk` (`scservo_sdk`) kullanıyordu. Bu yüzden `scservo_sdk` satırının başarısız olması tek başına sorun değildir — asıl test `lerobot-find-port` ve kalibrasyonun çalışmasıdır.

### GPU (NVIDIA) kontrolü — sadece eğitim için

* `CUDA: True` → eğitimi kendi bilgisayarınızda GPU ile yapabilirsiniz.
* `CUDA: False` ve NVIDIA ekran kartınız **varsa**: Windows'ta PyPI'daki varsayılan PyTorch genelde **yalnızca CPU** sürümüdür. https://pytorch.org/get-started/locally/ adresinden Windows + pip + CUDA seçip verilen komutla torch'u yeniden kurun, sonra LeRobot'u tekrar `pip install -e ...` ile kurun.
* GPU yoksa: teleop, kayıt ve çalıştırma için sorun değil; eğitimi **Google Colab** veya **Hugging Face Jobs** ile yapabilirsiniz (bkz. [07](07_YAPAY_ZEKA_VERI_KAYDI_VE_EGITIM.md)).

---

## 6. WSL kullanmayın (öneri)

Windows'ta doğrudan (yerel) çalıştırın. WSL2 içinde USB/IP ile seri port kullanımı bağlantı kopmalarına yol açabiliyor (topluluk deneyimi). LeRobot v0.4.0 ve sonrası Windows'ta yerel olarak çalışıyor.

---

## 7. Hugging Face hesabı (veri kaydı ve eğitim için, şimdilik isteğe bağlı)

1. https://huggingface.co adresinde hesap açın.
2. https://huggingface.co/settings/tokens → **"Write"** yetkili token oluşturun.
3. Terminalde giriş yapın (token'ı sizden isteyecek; kendiniz yapıştırın, kimseyle paylaşmayın):

```powershell
hf auth login
hf auth whoami      # kullanıcı adınızı gösterir
```

---

## Kontrol listesi

- [ ] `git --version` çalışıyor
- [ ] `conda activate lerobot` sonrası `python --version` → 3.12.x
- [ ] `ffmpeg -version` çalışıyor
- [ ] `lerobot-find-port` iki COM port listeliyor

Sonraki adım: [04 — Kalibrasyon ve Motor ID](04_KALIBRASYON_VE_MOTOR_ID.md)

---

## Kaynaklar

* LeRobot kurulum (Python 3.12, miniforge, ffmpeg, extras): https://huggingface.co/docs/lerobot/installation
* LeRobot SO-101 (`pip install -e ".[feetech]"`): https://huggingface.co/docs/lerobot/so101
* LeRobot GitHub: https://github.com/huggingface/lerobot
* Seeed wiki (Python 3.12, ffmpeg 7.1.1 önerisi): https://wiki.seeedstudio.com/lerobot_so100m_new/
* Windows'ta LeRobot deneyimi (v0.4.0+, WSL2 sorunları, `requires-python >=3.12`): https://zenn.dev/komination/articles/464cb07be1b77f
* Miniforge: https://conda-forge.org/download/
* PyTorch kurulum seçici: https://pytorch.org/get-started/locally/
* **DOĞRULANMADI:** winget paket kimlikleri (`CondaForge.Miniforge3`, `Anaconda.Miniconda3`) — çalışmazsa resmi siteden .exe ile kurun; Windows'ta PyPI torch'un CPU-only olması (genel bilgi, LeRobot dokümanında "Windows PyPI varsayılan wheel'lerini kullanır" ifadesi var).
