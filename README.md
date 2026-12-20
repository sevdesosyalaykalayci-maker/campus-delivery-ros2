# Campus Delivery — Boğaziçi Güney Kampüs çok robotlu kargo teslimatı

ROS 2 Jazzy · Gazebo Harmonic · Nav2 · SLAM Toolbox

- **Sıfırdan kurulum (Ubuntu → ROS 2 → GitHub → NVIDIA): [docs/SETUP.md](docs/SETUP.md)**
- Yol haritası: [ROADMAP.md](ROADMAP.md)
- Ekip planı (4 kişi, 8 hafta): [docs/TEAM_PLAN.md](docs/TEAM_PLAN.md)
- Arayüz sözleşmesi (topic, TF, servis): [docs/INTERFACES.md](docs/INTERFACES.md)
- **İlerleme günlüğü, bilinen sorunlar, görev sahipleri: [docs/PROGRESS.md](docs/PROGRESS.md)**

## Kurulum

```bash
# ayrıntılı adımlar: docs/SETUP.md
./setup/install_deps.sh          # bir kez (sudo ister)
cd ~/campus-delivery-ros2        # repoyu klonladığın klasör
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

## Çalıştırma

```bash
# her şey: Gazebo + 2 robot + SLAM + harita birleştirme + Nav2 x2 + fleet_manager + RViz
ros2 launch campus_delivery_bringup bringup.launch.py
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true   # hibrit laptopta NVIDIA kartı

# kayıtlı harita + AMCL; robotlar "3 tur" senaryosunun istasyonu yanında başlar
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station

# yürüyen insanlar bringup ile gelmez, ikinci terminalde:
ros2 launch campus_delivery_navigation pedestrians.launch.py

# 3 duraklı kısa senaryo: 10 yakın noktadan rastgele 3'ü (bringup'ı start:=station fleet:=false ile açın)
ros2 run campus_delivery_tasks three_stop_demo                          # -p seed:=4 aynı seçimi tekrarlar

# RViz'de "2D Goal Pose" araçlarından birincisi heavy'ye, ikincisi agile'a hedef gönderir.
# "campus markers" grubu: durak adları, dar geçitler, kapanabilir bölgeler, robot etiketleri
# (durum, taşınan koli, sıradaki durak), yayalar ve teslimat planları (campus_markers.py,
# sim.launch.py açar).

# örnek kargo istekleri -> atama + rota planı
ros2 run campus_delivery_tasks demo_requests

# teleop (ör. agile)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/agile/cmd_vel
```

## Paketler

| Paket | İçerik |
|-------|--------|
| `campus_delivery_interfaces` | CargoRequest, RobotStatus, PlanStop, DeliveryPlan, SubmitCargoRequests |
| `campus_delivery_description` | heavy & agile xacro modelleri (LiDAR, IMU, enkoder) |
| `campus_delivery_gazebo` | `campus_layout.yaml` → dünya üretici, köprüler, `sim.launch.py` |
| `campus_delivery_slam` | EKF odometri, robot başına slam_toolbox, `robot_scan_filter`, bilinen pozlu `map_merger` (`/map`) |
| `campus_delivery_navigation` | tek şablondan robot başına Nav2 (RPP + SmacPlanner2D) |
| `campus_delivery_tasks` | görev atama + çok duraklı rota (`planning.py`), `fleet_manager` |
| `campus_delivery_bringup` | tümünü açan launch + RViz ayarı |

## Test

```bash
colcon test && colcon test-result --verbose
```

## Ekip çalışma düzeni

- **Herkes kendi görevini kendi Claude oturumunda yürütür.** Oturumun başında bağlam olarak
  [docs/INTERFACES.md](docs/INTERFACES.md), [docs/TEAM_PLAN.md](docs/TEAM_PLAN.md) ve
  [ROADMAP.md](ROADMAP.md) verilir; böylece herkesin Claude'u aynı topic, frame ve namespace
  isimlerini kullanır.
- **Arayüz isimleri değişmez.** Değişmesi gerekiyorsa önce ekibe sorulur; `INTERFACES.md` ve
  ilgili kod **aynı PR'da** değişir.
- **Dallar:** her görev kendi dalında çalışır:
  `gorev1-dunya/<konu>`, `gorev2-slam/<konu>`, `gorev3-nav/<konu>`, `gorev4-gorev-atama/<konu>`.
- **main'e sadece PR ile** ve en az bir ekip arkadaşının onayıyla birleştirilir. `main` her zaman
  derlenir (`colcon build && colcon test` geçmeli).
- **Her anlamlı adımdan sonra [docs/PROGRESS.md](docs/PROGRESS.md) güncellenir ve commit/push edilir.**
  Yeni bir Claude oturumu önce README, PROGRESS, INTERFACES, TEAM_PLAN ve ROADMAP'i okur.
- **Haftalık demo:** kilometre taşları (KT0–KT5) [docs/TEAM_PLAN.md](docs/TEAM_PLAN.md) içinde.
