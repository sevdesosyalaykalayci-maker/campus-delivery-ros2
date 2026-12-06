# İlerleme Günlüğü (PROGRESS)

Yeni bir Claude oturumu (ya da yeni ekip üyesi) önce şunları okur:
[README](../README.md) → bu dosya → [INTERFACES](INTERFACES.md) → [TEAM_PLAN](TEAM_PLAN.md) → [ROADMAP](../ROADMAP.md).
Her anlamlı adımdan sonra bu dosya güncellenir, commit edilir ve push edilir.

## Görev sahipleri

| Görev | Konu | Paketler | Sahibi | Dal öneki |
|-------|------|----------|--------|-----------|
| Görev 1 | Dünya + robotlar | `campus_delivery_gazebo`, `campus_delivery_description` | ? | `gorev1-dunya/` |
| Görev 2 | SLAM + lokalizasyon + harita birleştirme | `campus_delivery_slam` | ? | `gorev2-slam/` |
| Görev 3 | Nav2 + engelden kaçınma | `campus_delivery_navigation` | sevde | `gorev3-nav/` |
| Görev 4 | Görev atama + rota | `campus_delivery_tasks`, `campus_delivery_interfaces` | ? | `gorev4-gorev-atama/` |

## Şu an çalışan komutlar

```bash
cd ~/campus-delivery-ros2                 # repo kökü (sevde'nin makinesinde ~/claude/campus_delivery_ws)
# sıfırdan kurulum: docs/SETUP.md
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
colcon test && colcon test-result --verbose        # 29 test: 25 geçti, 4 atlandı (copyright), 0 hata

ros2 launch campus_delivery_bringup bringup.launch.py                      # hepsi + RViz + Gazebo GUI
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false # headless
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true      # NVIDIA kartında
ros2 run campus_delivery_tasks demo_requests                                # örnek kargo istekleri
```

RViz: üstteki iki "2D Goal Pose" aracından birincisi `/heavy/goal_pose`, ikincisi `/agile/goal_pose`.

---

## Günlük

### 2026-12-05 — Ortam ve iskelet
- Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8.15) hazır; Nav2 1.3.14, slam_toolbox 2.8.5,
  robot_localization kuruldu (`setup/install_deps.sh`).
- 7 paketli workspace: `interfaces`, `description`, `gazebo`, `slam`, `navigation`, `tasks`, `bringup`.
- [ROADMAP.md](../ROADMAP.md) (10 aşama), [TEAM_PLAN.md](TEAM_PLAN.md) (4 kişi × 8 hafta, KT0–KT5),
  [INTERFACES.md](INTERFACES.md) (topic/TF/servis sözleşmesi).

### 2026-12-05 — Robotlar ve dünya
- **heavy**: 1.0×0.75 m, 4 teker skid-steer, 50 kg, LiDAR 20 m (direk üstünde, kargo kasasını görmesin diye).
- **agile**: 0.42×0.32 m diferansiyel, 8 kg, LiDAR 12 m. İkisinde de IMU + tekerlek enkoderi.
- Tek ortak TF ağacı, önekli çerçeveler (`heavy/base_link` …), `robot_state_publisher` `frame_prefix`.
- Dünya `campus_layout.yaml`'dan üretiliyor (şematik): 7 bina, ağaçlar, banklar (0.8 m, iki LiDAR da görüyor),
  dağıtım merkezi, 8 teslimat noktası, **0.70 m kapılı duvarlı bahçe** (sadece agile sığar).

### 2026-12-05 — Görev atama çekirdeği
- `planning.py`: kapasite, önce-al-sonra-bırak, dar geçit, öncelik; en ucuz ekleme + yerel arama.
  `fleet_manager` servisi (`/fleet/submit_requests`) + `demo_requests`. 7 birim testi.

### 2026-12-05 — SLAM, harita birleştirme, Nav2
- Robot başına `slam_toolbox` (async, lifecycle) → `/heavy/map`, `/agile/map`; `map → <ns>/map` statik TF = spawn pozu.
- `map_merger` (numpy): bilinen pozlarla `/map` üretir; kural işgal > serbest > bilinmiyor.
- `robot_scan_filter`: diğer robotu SLAM taramasından siler (yoksa robotlar birbirini kalıcı engel olarak haritaya yazıyordu).
- **EKF** (`robot_localization`): tekerlek hızı + IMU gyro → `<ns>/odom → <ns>/base_footprint`.
  Gerekçe: heavy skid-steer, dönüşte tekerlek odometrisi yaw'ı ~%60 hatalı ölçüldü (Gazebo gerçek pozu ile karşılaştırma).
  Ayrıca heavy'nin DiffDrive iz genişliği kaymaya göre kalibre edildi (0.67 → 1.10 m etkin).
- Nav2: **tek şablon** (`nav2_template.yaml`) + `robots.yaml` → robot başına RPP + SmacPlanner2D + behavior/bt/waypoint/velocity_smoother.
  heavy dairesel r=0.62 m; agile poligon footprint (iç yarıçap 0.19 m).
- `bringup.launch.py` + RViz ayarı.

### 2026-12-05 — GitHub
- Özel repo açıldı, `main` push edildi. Bundan sonra her görev kendi dalında çalışır, `main`'e PR ile girer.

### 2026-12-05 — Kurulum rehberi ve NVIDIA
- `docs/SETUP.md`: Ubuntu 24.04 (USB, dual boot, BitLocker, Secure Boot/MOK) → ROS 2 Jazzy (ros2-apt-source) →
  proje bağımlılıkları + rosdep → GitHub (`gh auth login`, davet, clone) → derleme/çalıştırma → NVIDIA → sık sorunlar.
- NVIDIA sürücüsü (620.73) kuruldu; `sim.launch.py` ve `bringup.launch.py`'ye `use_nvidia:=true` argümanı eklendi
  (PRIME render offload; varsayılan `false`, NVIDIA'sız makinelerde değişiklik yok).
- Doğrulandı: `use_nvidia:=true` ile `gz sim server` ve `gz sim gui` RTX 3050'de (nvidia-smi), gerçek zaman oranı 1.0, LiDAR 10 Hz.
- `rosdep init/update` yapıldı; `rosdep check --from-paths src -i` → "All system dependencies have been satisfied" (eksik bağımlılık yok).

### 2026-12-05 — Doğrulama (headless, uçtan uca)
- `colcon build` 7 paket ✔, `colcon test` ✔ (planlama, harita birleştirme, tarama filtresi, Nav2 şablonu + lint).
- Senaryo: agile → bahçe (14, 7) dar kapıdan; heavy → meydan (4, −3); heavy için bahçeye `ComputePathToPose`.
- Sonuç (EKF ile, ardışık): bkz. "Son test" aşağıda.

**Son test (EKF ile, ardışık, 13:45):**

| Adım | Sonuç |
|------|-------|
| agile → bahçe (0.70 m kapıdan) | ✅ SUCCEEDED, 80 s |
| heavy → meydan | ✅ SUCCEEDED, 40 s |
| heavy için bahçeye plan | ✅ reddedildi (`TIMEOUT 207`: 2 s içinde yol bulunamadı) |
| agile için bahçeye plan | ✅ 6 pozluk yol |
| Konum hatası (TF tahmini vs Gazebo gerçek) | heavy 0.04 m, agile 0.08 m |

Önceki denemelerden öğrenilenler: EKF'den önce robotların tahmini konumu gerçekten 5–15 m sapıyordu
(heavy skid-steer kayması); robotlar birbirini SLAM haritasına engel olarak yazıyordu (tarama filtresi
eklendi); iki robot aynı anda yollandığında agile, heavy'nin park ettiği yerde takılabiliyor (bilinen sorun 2).

### 2026-12-06 — Görev 3: arayüz sözleşmesi, robotlar birbirini görüyor, yol verme (dal `gorev3-nav/robot-awareness`)
- [docs/interfaces/navigation.md](interfaces/navigation.md): Görev 3'ün beklediği girdiler (TF, `/map`, scan, odom),
  verdiği aksiyonlar/topicler, Görev 4 durak listesinin `follow_waypoints`'e çevrilmesi, `robots.yaml` alanları.
- **Robotlar birbirini görüyor (bilinen sorun 1):** `robot_obstacle_scan` diğer robotların TF pozundan sanal tarama
  (`/<ns>/robots_scan`) üretir; iki costmap'te ayrı `robots_layer` (ObstacleLayer, `inf_is_valid`) işler.
  `robots.yaml`'a `body` ve `priority` eklendi.
- **Yol verme (bilinen sorun 2):** `traffic_manager` hız zincirine girdi (`cmd_vel_nav → cmd_vel_gated → velocity_smoother`).
  Kural: önündeki 4 m'lik planlar çakışırsa zaten yolda olan önce geçer, değilse düşük `priority` (agile) bekler;
  20 s'de kilitlenme kırıcı. `/<ns>/yielding` yayınlanır. `movement_time_allowance` 15 → 25 s.
- Launch argümanları: `robot_awareness:=true|false`, `traffic:=true|false` (`navigation.launch.py`).
- Testler: `test_robot_awareness.py` (5), `test_traffic.py` (8), şablon testine 2 test → paket 44 test, 0 hata.

**Sim testi (headless, 15:00–15:30):**

| Senaryo | Önce (`robot_awareness:=false traffic:=false`) | Sonra |
|---------|------|-------|
| agile duruyor, heavy (−12.5,−8) → (−3,−8), yol agile'ın üstünden | heavy'nin costmap'inde agile maliyeti **0**, merkezler arası min **0.44 m** → **çarptı** (agile 81° döndü) | maliyet **100** (lethal), heavy etrafından dolaştı, min **1.35 m**, 17 s ✅ |
| karşı karşıya: heavy → (−2,−8), agile → (−15,−8) | — | agile 6 s bekledi, heavy geçti, ikisi de ✅ (20.6 s / 24.5 s), min **1.39 m** |

- Bulunan (Görev 2'ye): birleşik `/map`'te (−3.5,−5)…(2,−10) arasında gerçekte olmayan çapraz bir duvar çizgisi
  çıkıyor (bilinen sorun 8). Tahmin: heavy hızlanırken öne yatıyor, 0.68 m'deki LiDAR yere çarpıyor.

### 2026-12-06 — Görev 3: madde 3–7 (boyut, yayalar, kapanan yollar, çok duraklı yürütme, metrikler) (dal `gorev3-nav/robot-awareness`)
- **Madde 3, boyuta göre planlama:** iki robotun footprint'i de dikdörtgen (gövde + 3 cm). heavy 1.06×0.81 m, iç yarıçap
  0.405 m, yani 0.70 m kapıdan plan üretemez. agile 0.48×0.38 m. `robot_radius` = çevrel yarıçap (0.67 / 0.31).
- **Madde 4, yürüyen öğrenciler:** `collision_monitor` hız zincirinin sonuna eklendi (`approach`, heavy 1.0 s / agile 0.6 s,
  LiDAR + `robots_scan`). Test aracı `pedestrians.launch.py`: 6 öğrenci (silindir), Gazebo `create/set_pose` servisleriyle
  hareket ediyor. Robotun önünde duruyorlar, yoksa robotun içinden geçip planı "start occupied" ile çökertiyorlardı.
- **Madde 5, kapanan yollar:** `closure_manager` (`config/closures.yaml`) → `/keepout_filter_mask` → global costmap `KeepoutFilter`.
  `/fleet/blocked_paths` ile `close:<id>` / `open:<id>`, durum `/fleet/closed_paths`'te.
- **Madde 6, çok duraklı yürütme:** `plan_executor`: `/fleet/plans` → `/<ns>/follow_waypoints` (aynı yerdeki ardışık duraklar
  birleşir). `stop_on_failure: true` + başarısız durağı 3 s arayla 3 kez yeniden dene, sonra atla. `/fleet/robot_status`
  ve `/<ns>/plan_execution` yayınlanıyor.
- **Madde 7, metrikler:** `nav_metrics` hedef başına CSV satırı (`~/.ros/campus_metrics/`): süre, sonuç, yol, yeniden planlama,
  kurtarma, yol verme süresi, en küçük boşluk, çarpışma / ramak kala.
- Launch argümanları (hepsi varsayılan açık): `collision_monitor`, `keepout`, `executor`, `metrics`, `metrics_dir`.
- Testler: `test_scenarios.py` (8) eklendi, şablon testine 1 test → paket 53 test, 0 hata.

**Sim testleri (headless, 16:00–16:35):**

| Test | Sonuç |
|------|-------|
| agile → garden_cafe (0.70 m kapı), collision_monitor açık | ✅ 62 s |
| heavy → bahçe `ComputePathToPose` | ✅ reddedildi (207), agile için 6 pozluk yol |
| `close:square_center`, heavy (6,−7)'ye | ✅ costmap'te bölge lethal, heavy etrafından dolaştı (52 s); `open` sonrası serbest |
| **Uçtan uca:** 6 kargo (`demo_requests`) → fleet_manager → plan_executor, 6 yürüyen öğrenci, 60. saniyede `square_center` kapatıldı | heavy 6/6 durak ✅ (217 s); agile 5/6 durak (garden_cafe ❌, aşağıda); **0 çarpışma**, 3 ramak kala (< 0.20 m); agile başta 15 s yol verdi; heavy kapanan meydan yüzünden bir bacakta 24 yeniden planlama yaptı |

CSV: [results/2026-12-06_gorev3_e2e_nav_metrics.csv](results/2026-12-06_gorev3_e2e_nav_metrics.csv)

- agile'ın garden_cafe hatası: ~5 dk sürüşten sonra birleşik `/map`'te kapının ortasında hayalet engel ve 0.2 m kaymış ikinci
  duvar çizgisi vardı (SLAM kayması). Kapıda agile için boşluk zaten 0.32 m, bu yüzden planlayıcı yol bulamadı
  (bilinen sorun 9). Taze haritada aynı hedef başarılı. Çözüm: kayıtlı harita + lokalizasyon modu (Görev 2, KT2).

### 2026-12-06 — Görev 3: kod tamamen İngilizce
- sevde'nin kuralı: kod (isimler, yorumlar, docstring'ler, config yorumları) İngilizce; dokümanlar ve açıklamalar Türkçe kalır.
- `campus_delivery_navigation` içindeki Türkçe kalıntılar ("madde N", "Görev N") İngilizceye çevrildi ("item N", "Task N").

### 2026-12-06 — Görev 3: kod tamamen İngilizce
- sevde'nin kuralı: kod (isimler, yorumlar, docstring'ler, config yorumları) İngilizce; dokümanlar ve açıklamalar Türkçe kalır.
- `campus_delivery_navigation` içindeki Türkçe kalıntılar ("madde N", "Görev N") İngilizceye çevrildi ("item N", "Task N").

### 2026-12-06 — Görev 3: yavaş bölgeler (speed filter) (dal `gorev3-nav/speed-filter`)
- `speed_zone_manager` + `config/speed_zones.yaml` → `/speed_filter_mask` → global costmap `SpeedFilter` → `/<ns>/speed_limit` → RPP.
  Bölgeler: meydan %60, dağıtım merkezi %40, öğrenci merkezi ve yemekhane girişi %50, kütüphane girişi %50 (başta kapalı).
  Çalışırken `/fleet/speed_zones` `enable:<id>` / `disable:<id>`. Launch argümanı `speed_zones:=true|false`.
- `collision_monitor`'a `SlowNear` eklendi: robotun etrafında (heavy 1.3 m, agile 0.7 m) bir şey varsa yarı hız.
- Testler: 4 yeni test → paket 57 test, 0 hata.
- Sim (heavy, (−12.5,−8) → (20,−4), 132 s ✅): dağıtım merkezinde en fazla **0.28 m/s** (%40), meydanda **0.42 m/s** (%60),
  bölge dışında **0.70 m/s** (tam hız). `/heavy/speed_limit`: 60 → 0.
- Raporla ilgili işler (RPP/MPPI ve planlayıcı karşılaştırması, grafikler) sevde'nin isteğiyle sistem tamamlanınca yapılacak.

### 2026-12-06 — Görev 3: dikkatsiz yayalar + ikinci uçtan uca test (dal `gorev3-nav/speed-filter`)
- `pedestrian_sim`: yaya başına `attentive` (varsayılan true). Dikkatsiz yayalar (ped_2, ped_3, ped_6) robotu fark etmez,
  sadece bir sonraki adımı robotun gövdesine girecekse durur (ışınlanan modeller robotun içinden geçmesin diye).
- Uçtan uca test 2 (6 kargo, 3 dikkatli + 3 dikkatsiz yaya, yavaş bölgeler açık, 60. saniyede `square_center` kapatıldı):
  **12/12 durak teslim, 0 çarpışma**, 2 ramak kala. agile 440 s, heavy 659 s (test 1'de 217 s).
  Süre artışının nedenleri: yavaş bölgeler (meydan %60, dağıtım merkezi %40), yakınlık yavaşlaması ve yemekhane yolunda
  dikkatsiz ped_6'nın heavy'nin önünü kesmesi (bir bacak 243 s, 8 kurtarma). İki planın ilk durağı aynı noktaydı
  (distribution_center): agile heavy'nin çekilmesini bekledi, ilk denemesi başarısız oldu, yeniden denemede tamamladı.
  CSV: [results/2026-12-06_gorev3_e2e2_inattentive_nav_metrics.csv](results/2026-12-06_gorev3_e2e2_inattentive_nav_metrics.csv)
- Görev 4'e not: iki robota aynı anda aynı alım noktası verilince ikincisi bekliyor; dağıtım merkezinde iki ayrı yükleme
  noktası (ör. `distribution_center_a/b`) olması daha iyi olur.

## Bilinen sorunlar

| # | Sorun | Etki | Kimde |
|---|-------|------|-------|
| 1 | ~~heavy'nin LiDAR'ı (0.68 m) agile'ı (üst yüzey ~0.28 m) **görmüyor** → heavy agile'a çarpabilir~~ ✅ `robots_layer` ile çözüldü (dal `gorev3-nav/robot-awareness`) | — | Görev 3 |
| 2 | ~~İki robot aynı anda gidince yol verme yok~~ ✅ `traffic_manager`. Kalan: heavy'nin agile'ın **tam yolunda park etmesi** (heavy hedefini bitirmiş) durumunda agile etrafından dolaşmalı, dar geçitte dolaşamaz → Görev 4 park noktalarını yol dışına koymalı | düşük | Görev 3/4 |
| 3 | Bilinmeyen alanda plan (`allow_unknown`) → robot önce duvar arkasına plan yapıp sonra düzeltiyor; bahçe tam haritalanmadan heavy'ye "yol yok" cevabı garanti değil | orta | Görev 2/3 (önce haritala, sonra kayıtlı haritada çalış) |
| 4 | heavy skid-steer kayması: kalibrasyon yaklaşık; EKF IMU ile düzeltiyor | düşük | Görev 1/2 |
| 5 | Dünya şematik; gerçek kampüs ölçüleri yok | — | Görev 1 (H1–H2) |
| 6 | CPU yükünde controller 20 Hz yerine ~12 Hz (NVIDIA ile tekrar ölçülmeli: `use_nvidia:=true`) | düşük | herkes |
| 8 | Birleşik `/map`'te sahte çapraz duvar çizgisi (heavy LiDAR'ı yere çarpıyor olabilir: hızlanırken öne yatma) | orta | Görev 2 (+ Görev 1: LiDAR yüksekliği/eğimi) |
| 9 | Uzun sürüşten sonra SLAM kayması 0.70 m bahçe kapısını haritada kapatıyor; agile garden_cafe'ye gidemiyor (uçtan uca test) | orta | Görev 2 (kayıtlı harita + lokalizasyon) |
| 10 | Test yayaları (`pedestrian_sim`) ışınlanan statik modeller; fiziksel çarpışma yok, sadece LiDAR görüyor. Robot önünde durarak "kibar" davranıyorlar | düşük | Görev 1 (`<actor>`) |
| 7 | `planner_server` heavy→bahçe bazen `TIMEOUT (207)` döndürüyor (büyük harita + bilinmeyen alan); "yol yok" ile aynı anlam ama süre 2 s | düşük | Görev 3 |

## Sıradaki adımlar

1. ✅ GitHub reposu açıldı (özel): https://github.com/sevdesosyalaykalayci-maker/campus-delivery-ros2 — ekip arkadaşlarını Settings → Collaborators'tan repo sahibi ekler.
2. KT0 (H1): herkes klonlar, derler, `bringup.launch.py` açar.
3. Görev 2: tüm kampüsü haritala, kaydet, localization modu.
4. ✅ Görev 3: 7 maddenin hepsi `gorev3-nav/robot-awareness` dalında (PR bekliyor). Sıradaki Görev 3 işi: kayıtlı haritada tekrar ölçüm, RPP / MPPI karşılaştırması (H5).
5. Görev 4: Nav2 `ComputePathToPose` ile robot başına mesafe matrisi.
