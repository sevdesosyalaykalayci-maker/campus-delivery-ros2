# Kurulum Rehberi (sıfırdan)

Bu rehber, boş bir bilgisayardan projeyi çalıştırmaya kadar her adımı sırayla anlatır.
Hedef sürüm: **Ubuntu 24.04 LTS · ROS 2 Jazzy · Gazebo Harmonic**.
Toplam süre: kurulumla birlikte ~2 saat (çoğu indirme).

İçindekiler
1. [Ubuntu 24.04 kurulumu](#1-ubuntu-2404-kurulumu)
2. [ROS 2 Jazzy kurulumu](#2-ros-2-jazzy-kurulumu)
3. [Projenin bağımlılıkları](#3-projenin-bağımlılıkları)
4. [GitHub ve repoyu klonlama](#4-github-ve-repoyu-klonlama)
5. [Derleme ve çalıştırma](#5-derleme-ve-çalıştırma)
6. [NVIDIA ekran kartı (hibrit laptoplar)](#6-nvidia-ekran-kartı-hibrit-laptoplar)
7. [Sık karşılaşılan sorunlar](#7-sık-karşılaşılan-sorunlar)

---

## 1. Ubuntu 24.04 kurulumu

> WSL / sanal makine yerine **gerçek kurulum** öneriyoruz: Gazebo + LiDAR + RViz ekran kartı ister.

**Gerekenler:** en az 8 GB USB bellek, diskte en az **50 GB** boş yer (100 GB rahat), 16 GB RAM önerilir.

1. ISO'yu indir: <https://ubuntu.com/download/desktop> → *Ubuntu 24.04 LTS*.
2. USB'ye yaz:
   - Windows: **Rufus** (<https://rufus.ie>) — Bölüm düzeni *GPT*, hedef *UEFI*.
   - Windows/macOS/Linux: **balenaEtcher** (<https://etcher.balena.io>).
3. **Windows'un yanına kuracaksan (dual boot):**
   - Windows'ta *Disk Yönetimi* (Win+X → Disk Yönetimi) → C: sürücüsüne sağ tık → **Birimi Küçült** → 50–100 GB boş alan aç (biçimlendirme, boş bırak).
   - **BitLocker** açıksa önce kurtarma anahtarını not al (aka.ms/myrecoverykey) ya da BitLocker'ı geçici kapat; aksi hâlde Windows açılışta anahtar ister.
   - Windows'ta *Hızlı Başlangıç*'ı kapat (Denetim Masası → Güç Seçenekleri → Güç düğmelerinin yapacaklarını seçin).
4. USB'den başlat (açılışta F2/F12/Esc/Del — marka göre değişir), *Try or Install Ubuntu* → **Install Ubuntu**.
   - Dual boot: **"Install Ubuntu alongside Windows"** seçeneğini seç (ya da elle: boş alana ext4 `/`).
   - **"Install third-party software for graphics and Wi-Fi"** kutusunu işaretle.
   - **Secure Boot** açıksa, üçüncü parti sürücü için bir **MOK parolası** sorar. Basit bir parola belirle;
     yeniden başlatınca mavi **"Perform MOK management"** ekranı gelir → *Enroll MOK* → *Continue* → aynı parolayı gir.
     Bu adımı atlarsan NVIDIA sürücüsü yüklenmez.
5. Kurulum bitince güncelle:

```bash
sudo apt update && sudo apt full-upgrade -y
sudo reboot
```

## 2. ROS 2 Jazzy kurulumu

Resmi kaynak: <https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>
(Aşağıdaki komutlar oradaki güncel **ros2-apt-source** yöntemidir.)

```bash
# Dil ayarı (UTF-8)
sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Universe deposu
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe

# ROS 2 apt kaynağı (ros2-apt-source paketi)
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# ROS 2 Jazzy masaüstü + geliştirici araçları (colcon, rosdep, vcstool)
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

Her terminalde ROS otomatik yüklensin:

```bash
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
source ~/.bashrc
ros2 --help    # çalışıyorsa tamam
```

**Gazebo Harmonic** ayrıca kurulmaz: bir sonraki adımdaki `ros-jazzy-ros-gz` ile gelir
(`gz sim --version` → 8.x).

## 3. Projenin bağımlılıkları

Bu repoda kullanılan paketlerin tamamı (`src/*/package.xml` dosyalarından çıkarıldı):

```bash
sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-robot-localization \
  ros-jazzy-teleop-twist-keyboard \
  python3-numpy python3-yaml python3-pytest
```

Aynı liste repoda `setup/install_deps.sh` olarak da var. Sonra **rosdep** (eksik bir şey kaldıysa onu da kurar):

```bash
sudo rosdep init          # bilgisayarda bir kez; "already initialized" derse sorun değil
rosdep update
cd ~/campus-delivery-ros2
rosdep install --from-paths src --ignore-src -y
```

## 4. GitHub ve repoyu klonlama

Repo **özeldir**: önce repo sahibi seni *collaborator* olarak eklemeli. Gelen e-postadaki
**"View invitation" → "Accept invitation"** ile daveti kabul et (ya da <https://github.com/notifications>).

```bash
sudo apt install -y gh git
gh auth login
```

`gh auth login` soruları:

| Soru | Cevap |
|------|-------|
| Where do you use GitHub? | **GitHub.com** |
| Preferred protocol for Git operations? | **HTTPS** |
| Authenticate Git with your GitHub credentials? | **Yes** |
| How would you like to authenticate? | **Login with a web browser** |

Terminal `XXXX-XXXX` biçiminde tek kullanımlık bir kod gösterir → Enter → tarayıcıda
<https://github.com/login/device> açılır → kendi hesabınla giriş yap → kodu gir → **Authorize**.
Terminalde `✓ Logged in as <kullanıcı-adın>` görmelisin (`gh auth status` ile kontrol).

```bash
cd ~
git clone https://github.com/sevdesosyalaykalayci-maker/campus-delivery-ros2.git
cd campus-delivery-ros2

# commit'lerde görünecek isim (bir kez)
git config --global user.name  "Ad Soyad"
git config --global user.email "github-hesabındaki-eposta@ornek.com"
```

Sonra kendi görevinin dalını aç (dal adları [TEAM_PLAN.md](TEAM_PLAN.md) ve README'de):

```bash
git switch -c gorev3-nav/ilk-ayarlar     # örnek
```

## 5. Derleme ve çalıştırma

```bash
cd ~/campus-delivery-ros2
colcon build --symlink-install
source install/setup.bash      # her yeni terminalde (ya da ~/.bashrc'ye ekle)

colcon test && colcon test-result --verbose    # hepsi 0 hata olmalı
```

| Komut | Ne açar |
|-------|---------|
| `ros2 launch campus_delivery_bringup bringup.launch.py` | Gazebo + 2 robot + SLAM + harita birleştirme + Nav2 ×2 + fleet_manager + RViz |
| `ros2 launch campus_delivery_bringup bringup.launch.py gui:=false` | Gazebo penceresi olmadan (daha hafif), RViz açık |
| `ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false` | tamamen headless |
| `ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true` | Gazebo + RViz NVIDIA kartında (bkz. §6) |
| `ros2 launch campus_delivery_gazebo sim.launch.py` | sadece Gazebo + 2 robot |
| `ros2 run campus_delivery_tasks demo_requests` | örnek kargo istekleri → atama + rota planı |
| `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/agile/cmd_vel` | agile'ı klavyeyle sür |

RViz'de üstteki iki **2D Goal Pose** aracından birincisi heavy'ye, ikincisi agile'a hedef gönderir.

`.bashrc`'ye eklemek istersen:

```bash
echo "source ~/campus-delivery-ros2/install/setup.bash" >> ~/.bashrc
```

## 6. NVIDIA ekran kartı (hibrit laptoplar)

Çoğu laptopta iki kart vardır (Intel/AMD + NVIDIA). Gazebo varsayılan olarak zayıf olan dahili kartta çalışır.

```bash
lspci | grep -iE 'vga|3d'      # NVIDIA satırı görünüyorsa kartın var
nvidia-smi                      # tablo çıkıyorsa sürücü zaten kurulu
```

Sürücü yoksa:

```bash
sudo ubuntu-drivers install
sudo reboot                     # Secure Boot açıksa MOK ekranı gelir: Enroll MOK → parola (bkz. §1)
nvidia-smi                      # artık "NVIDIA GeForce ..." tablosu görünmeli
```

Gazebo'yu NVIDIA kartında çalıştırmak (PRIME render offload):

```bash
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true
# ya da elle, herhangi bir program için:
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch campus_delivery_gazebo sim.launch.py
```

Kısa yol (alias):

```bash
echo "alias gpu='__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia'" >> ~/.bashrc
source ~/.bashrc
gpu ros2 launch campus_delivery_bringup bringup.launch.py
```

Kartın gerçekten kullanıldığını görmek için sim açıkken başka bir terminalde `nvidia-smi`:
alttaki *Processes* listesinde `gz sim server` ve `gz sim gui` görünmeli.
(Bu repoda RTX 3050 laptop ile doğrulandı: ikisi de GPU'da, gerçek zaman oranı 1.0.)

**NVIDIA yoksa / sürücü sorunluysa:**
- `gui:=false` ile Gazebo penceresini kapat, RViz yeterli (sensörler yine çalışır).
- Son çare (çok yavaş, yazılımla çizim): `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch ...`

## 7. Sık karşılaşılan sorunlar

| Belirti | Sebep / çözüm |
|---------|---------------|
| `Package 'campus_delivery_...' not found` | Bu terminalde `source install/setup.bash` yapılmadı (ya da `colcon build` hiç çalışmadı). |
| `ros2: command not found` | `source /opt/ros/jazzy/setup.bash` eksik → §2'deki `.bashrc` satırı. |
| Aynı ağdaki arkadaşının robotları senin RViz'inde görünüyor / komutlar karışıyor | Herkes **farklı** `ROS_DOMAIN_ID` kullansın: `echo "export ROS_DOMAIN_ID=11" >> ~/.bashrc` (kişi başına 11, 12, 13, 14 gibi; 0–101 arası). |
| Gazebo penceresi siyah / çok yavaş | `use_nvidia:=true` dene (§6). Olmazsa `gui:=false`. |
| Gazebo açılıyor ama robot yok | İlk açılış yavaşsa birkaç saniye bekle; `ros2 topic list` içinde `/heavy/scan` var mı bak. Önceki Gazebo hâlâ açıksa kapat: `pkill -f "gz sim"`. |
| `rosdep install` "cannot locate rosdep definition" | `rosdep update` çalıştır; hâlâ olursa paketi §3'teki `apt` komutuyla kur. |
| `colcon test` flake8/pep257 hatası | Kod stil kuralı: satır ≤ 99 karakter, import sırası, docstring ilk satırı boş. Hata mesajı dosya:satır verir. |
| NVIDIA sürücüsü kurdum ama `nvidia-smi` hata veriyor | Yeniden başlatmadın ya da Secure Boot MOK kaydını atladın (§1). `sudo mokutil --sb-state` ile kontrol. |
