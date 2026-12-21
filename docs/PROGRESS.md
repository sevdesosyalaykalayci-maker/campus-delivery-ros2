# İlerleme Günlüğü (PROGRESS)

Yeni bir Claude oturumu (ya da yeni ekip üyesi) önce şunları okur:
[README](../README.md) → bu dosya → [INTERFACES](INTERFACES.md) → [TEAM_PLAN](TEAM_PLAN.md) → [ROADMAP](../ROADMAP.md).
Her anlamlı adımdan sonra bu dosya güncellenir, commit edilir ve push edilir.

## Görev sahipleri

| Görev | Konu | Paketler | Sahibi | Dal öneki |
|-------|------|----------|--------|-----------|
| Görev 1 | Dünya + robotlar | `campus_delivery_gazebo`, `campus_delivery_description` | Hüseyin | `gorev1-dunya/` |
| Görev 2 | SLAM + lokalizasyon + harita birleştirme | `campus_delivery_slam` | Sude | `gorev2-slam/` |
| Görev 3 | Nav2 + engelden kaçınma | `campus_delivery_navigation` | sevde | `gorev3-nav/` |
| Görev 4 | Görev atama + rota | `campus_delivery_tasks`, `campus_delivery_interfaces` | ? | `gorev4-gorev-atama/` |

## Şu an çalışan komutlar

```bash
cd ~/campus-delivery-ros2                 # repo kökü (sevde'nin makinesinde ~/claude/campus_delivery_ws)
# sıfırdan kurulum: docs/SETUP.md
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install && source install/setup.bash
colcon test && colcon test-result --verbose        # tümü 0 hata (copyright testleri atlanıyor)

ros2 launch campus_delivery_bringup bringup.launch.py                      # hepsi + RViz + Gazebo GUI
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false # headless
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true      # NVIDIA kartında
ros2 run campus_delivery_tasks demo_requests                                # örnek kargo istekleri
```

RViz: üstteki iki "2D Goal Pose" aracından birincisi `/heavy/goal_pose`, ikincisi `/agile/goal_pose`.
"campus markers" grubu (Görev 1, `campus_markers.py`): durak adları, dar geçitler, kapanabilir
bölgeler, robot etiketleri (durum, taşınan koli, sıradaki durak), yayalar ve teslimat planları.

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

### 2026-12-07 — Görev 2: gerçek poz, lokalizasyon hatası ölçümü, ilk deneyler (dal `gorev2-slam/lokalizasyon-hatasi`)
- **Derleme düzeltmesi:** `main`'in temiz klonu derlenmiyordu: `campus_delivery_description/CMakeLists.txt` git'te olmayan
  (boş olduğu için hiç commit'lenmemiş) `rviz/` klasörünü kuruyordu. Klasör hiçbir yerde kullanılmıyor, satırdan çıkarıldı.
- **`robot_scan_filter` + `inf` kontrolü:** slam_toolbox (jazzy) kaynağı okundu. `inf` ışınlar harita çiziminde (`AddScan`,
  `>= range_max` → yok sayılır), tarama eşlemede (`INVALID_SCAN`) ve nokta üretiminde atlanıyor. Diğer robot haritaya yazılmıyor,
  arkasındaki duvar da silinmiyor. Değişiklik gerekmedi.
- **Gerçek poz (ground truth):** robot modellerine Gazebo `OdometryPublisher` eklentisi (`common.xacro`, Görev 1 dosyası,
  sadece ekleme) → `/<ns>/ground_truth/odom` (çerçeve `map` = Gazebo dünyası, 30 Hz). Köprü ve launch Görev 2 paketinde:
  `ros2 launch campus_delivery_slam ground_truth.launch.py [log_dir:=...]`. Sadece değerlendirme için; SLAM/Nav2 kullanmıyor.
- **`localization_error` düğümü:** her gerçek poz örneği için TF'ten `map → <ns>/base_footprint` tahminini **aynı zaman
  damgasında** alır, `pose_error` (ROS'tan bağımsız, 11 birim testi) ile e_xy, ileri/yanal hata ve açı hatasını hesaplar;
  `/<ns>/localization_error`, CSV (10 Hz) ve 30 s'de bir özet (ortalama / RMSE / maks). Grafik:
  `python3 src/campus_delivery_slam/scripts/plot_loc_error.py <csv klasörü> -o grafik.png`.
- **Deneyler (teleop, `nav:=false`):**

| Deney | Robot | Yol | e_xy RMSE | e_xy maks | Not |
|-------|-------|-----|-----------|-----------|-----|
| 1 (çarpışmalı, ~16 dk) | heavy | — | 3.70 m | 12.8 m | t≈615 s dağıtım merkezinin doğu duvarına sürtündü: teker kayması → tahmin 2 m önde; ardından tarama eşleme yanlış eşleşti (açı hatası −29°), SLAM ıraksadı |
| 1 | agile | — | 11.1 m | 29.4 m | ilk ~10 dk RMSE 4.7 cm; sonra o da ıraksadı |
| 2 (temiz, ~4.5 dk) | heavy | 126 m | **0.18 m** | 0.46 m | açı RMSE 0.26°; kısa 0.4 m sıçramaları SLAM düzeltmeleri |
| 2 | agile | 83 m | 0.84 m | 1.34 m | t≈145 s dağıtım merkezinin KD köşesine çarptı; sonra hata **sabit ~1.1 m** (harita çerçevesinde hep batıya): SLAM kaymış odometriyi kabul edip haritayı kaymış çizmeye devam etti |

Grafik: [results/2026-12-07_gorev2_lokalizasyon_hatasi.png](results/2026-12-07_gorev2_lokalizasyon_hatasi.png) ·
CSV (deney 2): [heavy](results/2026-12-07_gorev2_deney2_loc_error_heavy.csv), [agile](results/2026-12-07_gorev2_deney2_loc_error_agile.csv)

- Sonuç: çarpışma/teker kayması anında odometri tabanlı tahmin sapıyor; SLAM ya sabit bir kaymayla devam ediyor ya da ıraksıyor.
  Bilinen pozlu `map_merger` için bu doğrudan **çift duvar** demek (bir robotun haritası kayınca diğeriyle hizası bozulur);
  bilinen sorun 8 ve 9'un olası açıklaması. Sıradaki: SLAM parametre ayarı, harita kaydı, kayıtlı haritada lokalizasyon.

### 2026-12-09 — Görev 2: otomatik haritalama turu, harita kaydı (KT1), harita doğruluğu (IoU), parametre deneyleri (dal `gorev2-slam/haritalama`)
- **`mapping_tour` düğümü + `config/mapping_tour.yaml`:** iki robotu sabit ara nokta rotasında Nav2 `/<ns>/follow_waypoints`
  ile **aynı anda** sürer (teleop çarpışmaları yok, tekrarlanabilir). Noktalar binalardan ≥1.5 m uzakta; heavy batı + güneybatı,
  agile doğu + bahçe (0.70 m kapıdan girip çıkıyor) + güney. Nav2 hedefi reddederse kaldığı noktadan 3 kez yeniden dener.
  **Dünya değişince noktalar güncellenmeli.** Tur ~7.5 dk, 0 kaçırılan nokta.
- **`scripts/save_maps.sh` (KT1):** çalışan oturumdan tek komutla birleşik `/map` + robot haritaları (`map_saver_cli`, .pgm/.yaml)
  + slam_toolbox poz grafikleri (`serialize_map`, lokalizasyon modu için). Örnek: `~/campus_delivery_maps/deneyA`.
- **Harita doğruluğu, `map_metrics` + `map_quality`:** dünya `campus_layout.yaml`'dan üretildiği için gerçek engeller biliniyor →
  aynı ızgaraya boyanıp sadece dış çizgisi alınır (2B LiDAR yüzey görür). **Toleranslı IoU** = tp/(tp+fp+fn); tp: τ (0.15 m)
  içinde gerçek yüzeyi olan dolu hücre; fn: görülmüş ama haritada olmayan yüzey (hiç görülmemiş yüzey sayılmaz, `cover` sütunu).
  Düz IoU 5 cm kaymada ~0'a düşüyor (testte gösterildi). `mean_d`: dolu hücrelerin en yakın gerçek yüzeye ortalama uzaklığı ≈ kayma.
  `ros2 run campus_delivery_slam map_quality <harita klasörü> [--tol 0.15] [--png <klasör>]`. 12 yeni test.
- **Deney A (Sude'nin makinesi, mevcut ayarlar):** heavy RMSE **0.14 m** (152 m), agile **0.77 m** (206 m). Harita: batı yarısı
  IoU 0.74 (τ=0.30 m'de 0.95), **doğu yarısı 0.35** (0.49), heavy haritası 0.76 / kayma 7 cm. Doğu yarısı (agile) ~1 m doğuya
  kaymış, bahçe dahil → bilinen sorun 9'un açıklaması. Çarpışma yok; kayma agile'ın doğu kenarındaki uzun düz yolda yavaş birikiyor
  (12 m LiDAR, az özellik, düz duvar dejenereliği: duvar boyunca konum belirsiz — hipotez).
  Grafikler: [harita vs referans](results/2026-12-09_gorev2_deneyA_harita_vs_referans.png) ·
  [lokalizasyon hatası](results/2026-12-09_gorev2_deneyA_lokalizasyon_hatasi.png)
- **Parametre deneyleri** (`slam.launch.py slam_params:=<yaml>` ile robot başına ayar; `scripts/run_slam_experiment.sh`,
  `config/experiments/`): sadece agile'ın ayarı değişti, heavy kontrol grubu.

| Deney (agile) | Değişiklik | agile RMSE | agile mean_d | heavy RMSE (değişmedi) |
|---|---|---|---|---|
| baseline ×3 | — | 0.46 / 0.56 / 0.77 m | 0.23 m | 0.08–0.19 m |
| wide_search | `correlation_search_space_dimension` 0.5 → 1.0 | 0.51 m | 0.28 m | 0.11 m |
| frequent_scans | `minimum_travel_distance/heading` 0.3 → 0.15 | 0.68 m | 0.31 m | 0.10 m |
| eager_loops ×2 | loop arama 3 → 6 m, zincir 10 → 5, eşik 0.35/0.45 → 0.30/0.40 | 0.33 / 0.71 m | 0.18 / 0.31 m | 0.22 / 0.17 m |
| combined | hepsi | 0.63 m | 0.27 m | (heavy turu başlamadı) |

  Sonuç: **koşudan koşuya değişkenlik (~0.3 m) parametre etkisinden büyük**; hiçbir ayar tekrarlanabilir iyileşme vermedi →
  `slam_toolbox.yaml` değiştirilmedi. heavy (20 m LiDAR) harita çıkarmada tutarlı biçimde daha iyi → teslimat haritası için öneri:
  kampüsü heavy ile haritala, bahçeyi agile ile tamamla. Robotlar teslimatta **kayıtlı haritada lokalizasyon** yapacak (H3).

### 2026-12-11 — Görev 2: kayıtlı haritada lokalizasyon (H3), tur noktalarının otomatik üretimi (dal `gorev2-slam/lokalizasyon`)
- Kararlar ve gerekçeleri tek yerde: [gorev2_kararlar.md](gorev2_kararlar.md).
- **`localization.launch.py` (H3):** `nav2_map_server` kayıtlı haritayı `/map`'te yayınlar, robot başına `nav2_amcl`
  `map → <ns>/odom` üretir (başlangıç pozu = spawn, `config/amcl.yaml`). `map → <ns>/map` statik TF'i korunuyor
  (`robot_scan_filter` açılışta bunu bekliyor). Bringup: `ros2 launch campus_delivery_bringup bringup.launch.py localization:=true [map:=<yaml>]`
  (varsayılan `false` = eski davranış). Varsayılan harita: `maps/campus.yaml` (Deney A).
  slam_toolbox lokalizasyon modu yerine AMCL: tek ortak harita, iki robot da tüm kampüste; Nav2'nin `map` çerçevesi değişmez.
- **Harita hatası mı, lokalizasyon hatası mı?** Aynı tur, AMCL ile:

| Harita | heavy RMSE | agile RMSE |
|---|---|---|
| Deney A SLAM haritası (doğu ~1 m kaymış) | 0.22 m | 0.65 m |
| Plandan üretilen kusursuz harita (`map_quality --export-plan`) | 0.31 m | 0.31 m |

  agile'ın hatasının yarısı harita kaymasından; AMCL taban hatası ~0.3 m. İki robot da tüm turu çarpmadan bitirdi.
- **`make_tour`:** tur noktalarını `campus_layout.yaml`'dan üretir (yeni dünyada elle nokta seçmeye gerek yok). Robot başına
  ulaşılabilir alan (BFS, gövde yarı genişliği), engelden ≥1.5 m adaylar, LiDAR menzilinden yüzeylerin %90'ını gören en az nokta
  (açgözlü küme örtüsü), jeodezik sıralama (en yakın komşu + 2-opt). Bahçe yalnızca agile'a düşer.
  `ros2 run campus_delivery_slam make_tour -o tour.yaml --png tour.png`; deney: `TOUR=tour.yaml scripts/run_slam_experiment.sh <ad>`.
  Otomatik tur (heavy 6, agile 11 nokta): 0 kaçırılan nokta; heavy IoU 0.76 / RMSE 0.13 m, agile 0.49 / 0.65 m (elle seçilen turla aynı seviye).

### 2026-12-11 — Görev 2: H5, m-explore `multirobot_map_merge` karşılaştırması (dal `gorev2-slam/map-merge-karsilastirma`)
- m-explore-ros2 (`robo-friends/m-explore-ros2`, Jazzy binary yok) ayrı çalışma alanında kaynaktan derlendi; komutlar
  `scripts/compare_map_merge.sh` başında. Karşılaştırma **çevrimdışı**: `scripts/map_replay.py` kayıtlı robot haritalarını
  (otomatik tur koşusu) `/<ns>/map`'te 1 Hz yayınlar, her birleştirici tek başına 60 s çalışır, CPU = (utime+stime)/süre,
  çıktı `map_quality` ile plana göre puanlanır. Aynı girdi → fark sadece birleştiriciden.
  `ROS_DOMAIN_ID=77 bash compare_map_merge.sh <harita klasörü> [çıktı klasörü]` (~5 dk).

| Birleştirici | IoU (τ=0.15) | batı / doğu | mean_d | CPU | RAM |
|---|---|---|---|---|---|
| Bizim `map_merger` (Python, bilinen poz, 1 Hz) | **0.63** | 0.79 / 0.47 | 0.18 m | %12 | 153 MB |
| m-explore, bilinen poz (C++, 4 Hz) | 0.58 | 0.70 / 0.45 | 0.18 m | %12 | 58 MB |
| m-explore, bilinmeyen poz (özellik eşleme) | eşleşme yok | — | — | %74 | 445 MB |

- **m-explore bilinen poz modunun tuzağı:** `init_pose` metre değil **piksel** olarak ve ters yönde uygulanıyor, harita
  origin'leri yok sayılıyor, birleşik haritanın origin'i her zaman merkezine konuyor (`merging_pipeline.h` setTransforms,
  `grid_warper.cpp`, `merging_pipeline.cpp` composeGrids). Spawn'ı metre olarak verince iki harita üst üste biniyor
  (IoU 0.10, kayma 2.4 m). Doğru kullanım: ızgara köşesi c = origin + spawn için `init_pose = −c / çözünürlük`; çıktı
  `map`'e geri taşınır (script bunu otomatik yapıyor). Bizim birleştirici `map → <ns>/map` TF'ini doğrudan kullanıyor.
- Hücre birleştirme kuralı ikisinde aynı (dolu > boş > bilinmeyen, m-explore `cv::max`). Batıdaki küçük fark muhtemelen
  m-explore'un görüntü bükmesindeki (warpAffine) 1 hücrelik yuvarlama — doğrulanmadı.
- **Bilinmeyen poz modu** 120 s'de (≈60 tahmin denemesi, güven eşiği 0.6 ve 0.3) agile haritasını heavy'ye **hizalayamadı**;
  çıktı yalnızca heavy haritası. Muhtemel sebep: iki harita kampüsün farklı yarılarında, ortak bölge az ve şematik dünyada
  ayırt edici köşe az (hipotez). H6'da daha çok örtüşen haritalarla denenecek.
- **Sonuç:** bilinen pozlarla bizim birleştirici en az onun kadar doğru ve kullanımı basit; CPU benzer, RAM'i 3 kat fazla
  (Python + 90×78 m tam ızgara). Teslimat sistemi bizim birleştiriciyle devam ediyor.
  [m-explore bilinen poz vs referans](results/2026-12-11_gorev2_h5_mexplore_bilinen_poz_vs_referans.png)

### 2026-12-11 — Görev 2: H6, başlangıç pozu bilinmeyen birleştirme + harita paylaşım gecikmesi (KT3) (dal `gorev2-slam/map-merge-karsilastirma`)
- **Yöntem:** m-explore'un poz tahmini (AKAZE özellikleri + eşleme + bundle adjustment, düğümle aynı ayar, güven 0.6)
  `scripts/mexplore_estimate` ile doğrudan iki haritaya uygulandı; `scripts/unknown_pose_test.py` gerçek ofseti harita
  origin'i + spawn'dan bilir. B haritasından 10 m × 5 m kesildi, çünkü m-explore eşleşme bulamayınca birim dönüşüm döndürüyor
  ve ofset sıfır olsaydı bu başarı gibi görünürdü. Başarı: konum hatası < 1 m ve |yaw| < 3°.

| Çift | Hizalanan | Not |
|---|---|---|
| Aynı haritanın iki parçası (örtüşme %33–89, 0/30/90° dönük) | 12/12 | konum hatası 0 piksel, yaw ±0.1° |
| heavy vs heavy, iki ayrı koşu (aynı bölge) | 5/7 | hata 0.08–0.52 m; 1 eşleşme yok, 1 yaw 6.6° yanlış |
| agile vs agile, iki ayrı koşu | 0/7 | agile haritaları kaymalı ve seyrek |
| heavy vs agile, aynı koşu (kampüsün iki yarısı) | 0/7 | ortak bölge az |

  Tahmin süresi 1–4 s; düğüm bu modda %74 CPU, 445 MB (H5). **Sonuç:** özellik eşlemeli birleştirme yalnızca haritalar
  neredeyse aynı göründüğünde çalışıyor; bizim senaryoda robotlar farklı bölgeleri haritaladığı için hiç çalışmadı →
  başlangıç pozlarının bilinmesi (spawn = dağıtım merkezi) bir tasarım kararı olarak kalıyor. Gerçek sistemde iki robot da
  aynı noktadan başladığı için bu varsayım makul.
- **Harita paylaşım gecikmesi** (`scripts/merge_latency.py`, robot haritası gelişi → bir sonraki birleşik harita, 70 s):
  bizim `map_merger` ortalama 0.52 s (en çok 0.74 s; 1 s'lik zamanlayıcı), m-explore bilinen poz 0.07 s. Uçtan uca bir tarama
  birleşik haritaya slam_toolbox'ın `map_update_interval` (2 s) + bu gecikme ile, yani ortalama ~1.5 s'de ulaşıyor. Nav2 için
  yeterli (harita teslimatta zaten kayıtlı ve sabit). İstenirse `publish_period` düşürülebilir.

### 2026-12-11 — Görev 3: fiziksel çit, yükleme noktası, senaryo; entegrasyon testi (dal `gorev3-nav/fiziksel-bariyer`, PR #8)
- Kararlar ve durum tek yerde: [gorev3_kararlar.md](gorev3_kararlar.md).
- `closure_manager` kapanan bölgeye Gazebo'da turuncu çit koyar (`closure_mode:=keepout|physical|both`, varsayılan `both`),
  açılınca yerin altına alır. `plan_executor` konumun `bays.<robot>` pozunu destekler. `scenario_runner` + `scenario.launch.py`.
- Bulunan hata: `bringup`'ta `sim.launch.py`'nin `world` argümanı (.sdf yolu) `navigation.launch.py`'ye sızıyordu → argüman `gz_world_name`.
- **Entegrasyon testi** (dal `entegrasyon` = main + `gorev2-slam/map-merge-karsilastirma` + `gorev4-gorev-atama/hareketli-depo` +
  `gorev3-nav/speed-filter` + bu dal; sevde'nin Ubuntu'su, headless, NVIDIA, RTF ≈ 1.0):
  - `colcon build` 7/7; `colcon test` 117 testten 116 geçti, tek hata `test_mobile_depot.py:295` E302 (flake8, Görev 4).
  - Demo senaryosu: 6 istek planlandı; 60. s'de `barrier_square_center_0..3` çıktı, 300. s'de gizlendi. agile 6/6 durak (≈375 s).
    heavy 8. dakikada 3/6'daydı: ilk dağıtım merkezi hedefi aborted (17 kurtarma), yeniden denemede başarılı; yield 29–48 s.
    0 çarpışma, 1 ramak kala (agile, 0.144 m).
  - `closure_mode:=physical` (maske yok): heavy (−12.5,−8) → (4,−3) çiti LiDAR'la görüp kuzeyinden dolandı, SUCCEEDED.
- Sıradaki Görev 3 işi: heavy'nin dağıtım merkezinde takılması (aynı alım noktası + yol verme; `bays` Görev 1 layout'una eklenirse çözülür).

### 2026-12-11 — Görev 3: büyük küçüğe yol verir, dağıtım merkezinde yan yana yükleme, depo modu uyumu (dal `gorev3-nav/yol-verme-yukleme`)
- **Sorun (demo koşusu):** iki robot aynı dağıtım merkezi noktasına (−10, −10.5) gönderiliyordu. `traffic_manager` bunu yol kesişmesi
  sanıp 20 s'de bir rolleri değiştirdi, ikisi sırayla bekledi; agile noktaya varınca heavy'nin planlayıcısı yol bulamadı
  ("exceeded maximum iterations"), heavy'nin ilk hedefi 97 s sonra düştü.
- **Değişiklikler (sevde'nin isteği):** `priority` heavy 1 / agile 2 (büyük bekler, küçük geçer); **aynı hedef kuralı** (hedefler
  < 1.5 m → durağa yakın olan tutar, değilse düşük öncelikli bekler, rol değişimi yok); `config/bays.yaml`: dağıtım merkezinde
  heavy (−11.0, −10.2), agile (−8.0, −10.5). İlk denenen heavy noktası (−12.0, −10.3) bina köşesine çok yakındı, RPP heavy'yi
  orada durdurdu. `robot_status` plan dışı Nav2 hedeflerinde de `NAVIGATING`; `submit`'siz senaryolar fleet_manager'ı beklemez,
  `config/scenarios/depot.yaml`; `navigation.md §3`'te `plan_execution` / `robot_status` sabit sözleşme.
- **Sim (sevde'nin Ubuntu'su, GUI, SLAM modu):** heavy 6/6 durak 448 s (önce 8. dakikada 3/6), agile 6/6 245 s (önce ~375 s);
  dağıtım merkezine ilk varış heavy 36 s / 0 kurtarma (önce 95 s'de aborted, 17 kurtarma); 0 çarpışma, 1 ramak kala.
  Karşı karşıya test: heavy 2.8 s bekledi, agile durmadan geçti, en yakın 2.0 m. `colcon test` navigation 50/50.
- **Kayıtlı harita + AMCL (`localization:=true`, aynı senaryo, headless; GUI sim de açıktı, RTF ~0.65):** agile 6/6, konum RMSE
  0.79 m. heavy ilk 360 s'de 0.06–0.20 m, sonra mühendislik yolunda (≈(23, −9)) AMCL ıraksadı (8 m, ~89° hata), heavy 4/6'da
  kaldı; dining_hall yolunda 3 çarpışma, 5 ramak kala. SLAM modundan belirgin kötü → Görev 2'ye (doğu yarısı ~1 m kaymış
  varsayılan harita olası sebep). Tekrar RTF 1.0'da ölçülmeli.
- **Depo modu duman testi** (`fleet:=false` + `mobile_depot.launch.py` + `depot.yaml`): senaryo fleet_manager'sız başladı,
  depo sürerken heavy `NAVIGATING`, park hâlinde `IDLE`. `east_walkway` çiti depo engineering'de tam bölgenin kenarına park ettiği
  için hiç konamadı (güvenlik kuralı) → senaryoda `garden_gate` ile değiştirildi. agile'da 1 çarpışma (min 0.017 m, 475 s), açık.

### 2026-12-11 — Görev 1: sahiplik + KT0 (Hüseyin'in makinesi, Windows 11 + WSL2)
- Görev 1'i Hüseyin üstlendi (dal öneki `gorev1-dunya/`).
- **KT0 ✅** WSL2 içinde ayrı bir Ubuntu 24.04 dağıtımında (`ros2-jazzy`): temiz klon, `rosdep check` eksiksiz,
  `colcon build` 7/7, `colcon test` 117 testten 116 (tek hata yine `test_mobile_depot.py:295` E302),
  `bringup.launch.py gui:=false` → iki robotta Nav2 aktif, `/map` ve iki LiDAR geliyor.
- Gerçek zaman oranı: `gui:=false` (RViz açık) ≈ **0.81**, Gazebo GUI + RViz ≈ 0.58 (Ryzen 7 6800H, 16 iş parçacığı).
  Darboğaz GPU değil işlemci: yük ortalaması ~43, Python düğümlerinin çoğu %50–80.
- **WSL kullanacaklar için notlar:**
  - Hibrit laptopta Mesa varsayılan olarak yazılımla çiziyor (`llvmpipe`). `~/.bashrc`'ye
    `export GALLIUM_DRIVER=d3d12` ve `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` →
    `glxinfo -B`: "D3D12 (NVIDIA GeForce RTX 3050 Laptop GPU)", OpenGL 4.6. Projedeki `use_nvidia:=true` (PRIME) WSL'de etkisiz.
  - Pencere başlığında `[WARN:COPY MODE]` görünürse WSLg yavaş moda düşmüştür: pencereler görev çubuğunda durur ama
    ekrana gelmez. Çözüm: `wsl --shutdown`, sonra yeniden başlat.
  - Repo Linux dosya sisteminde olmalı (`~/campus-delivery-ros2`); `/mnt/c` altında derleme çok yavaş.
- Sıradaki Görev 1 işleri: dağıtım merkezinde robot başına yükleme noktası (`bays`), spawn ↔ dağıtım merkezi yerleşimi
  (bilinen sorun 11), gerçek ölçekli kampüs (bilinen sorun 5, H2).

### 2026-12-11 — Görev 1: Güney Kampüs ölçekli planı, H1 (dal `gorev1-dunya/kampus-plani`)
- **Kaynaklar:** OpenStreetMap (bina çokgenleri, yollar, merdivenler) + Boğaziçi oryantiring haritası (1:4000; haritacı
  Büşra Nur Kulakoğlu, 2017; güncelleme Mehmet Akif Öğrenir, Mart 2026; oryantiringci arkadaşlarımızın desteğiyle).
  Atıflar [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §1'de.
- **Çerçeve:** x doğu, y kuzey; orijin Güney Meydan'ın merkezi (beş yaya yolunun buluştuğu OSM düğümü). Simülasyon alanı
  **330 × 315 m** (x −240…90, y −215…100): meydan, Perkins / Anderson, Rektörlük yanından inen yol, Güney Yemekhane,
  virajlı yol. `src/campus_delivery_gazebo/data/campus_frame.yaml`.
- **Oryantiring haritası OSM'ye oturtuldu** (kontrol noktası seçmeden: kaba ölçek/dönme araması + OpenCV ECC): ölçek
  1:4008, harita kuzeyden 2.1° dönük, birebir eşleşen 22 binada merkez farkı medyan 1.9 m; Dodge Hall, Rektörlük Konutu,
  Natuk Birkan'da 10–13 m (H2'de uydudan kontrol). Karar: binalar OSM'den, ağaç / duvar / zemin türü haritadan.
- **Çıktılar:** plan görseli `docs/img/kampus_plani.jpg`; 33 binanın köşe koordinatları `docs/kampus_binalari.csv` ve
  tablosu KAMPUS_PLANI.md §5'te; pencerede 2.3 km araç yolu, 1.5 km yaya yolu, 509 m merdiven.
- **Araçlar** `src/campus_delivery_gazebo/tools/` (çalışma zamanında kullanılmaz, kurulmaz): `osm_fetch.py`,
  `georef_orienteering.py`, `campus_plan.py`, ortak `campus_geo.py` ve `orienteering_map.py`. Test `test_campus_geo.py` (4).
- Dünya (`campus_layout.yaml`) **henüz değişmedi**. H2 kararları (döndürülmüş bina formatı, kampüs sınırı, virajlı yolun
  yumuşatılması, sürülebilir alan, zemin dokuları, konumlar) ve Görev 2/3'e etkisi KAMPUS_PLANI.md §6'da.

### 2026-12-11 — Görev 1: gerçek ölçekli Güney Kampüs dünyası, H2 (dal `gorev1-dunya/kampus-plani`)

- `config/campus_layout.yaml` artık üretiliyor: `tools/build_layout.py` (OSM + oryantiring haritası
  + elle tutulan `data/campus_design.yaml`). Ayrıntılar: [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.
- Dünya 330 × 315 m: 30 gerçek bina (43 döndürülmüş kutu), sürülemeyen alanların kenarında 1.0 m
  çitler (836 parça, tek model), 36 merdiven engeli, 48 ağaç, oryantiring sınıflarından üretilmiş
  tek zemin dokusu (asfalt, parke, çim, çalılık, orman toprağı). Virajlı yol 7 m yarıçaplı
  dönüşlerle yeniden çizildi.
- Konum anahtarları değişmedi; her birine gerçek binayı söyleyen `building` alanı eklendi.
  Depo Kız Yurdu'nun kuzeyindeki açık sahada; başlangıç noktaları depodan ≥ 9 m uzakta
  (bilinen sorun 11). `garden_cafe` 0.70 m kapılı duvarlı bahçede (yalnız agile).
- `buildings` satırına 6. değer yaw eklendi; Görev 2'nin `map_metrics.reference_occupancy`
  fonksiyonu buna göre güncellendi (ayrıca her engel yalnız çevresinde hesaplanıyor: 42 M hücrede
  0.6 s).
- Ölçümler (bu dizüstü, WSL): başsız açılış ~6 s, iki robotla gerçek zaman oranı ~0.95; SLAM +
  birleştirici açıkken 0.5–0.75 (birleşik harita 0.05 m'de 42 M hücre). LiDAR'lar çitleri görüyor,
  teleop ile iki robot da sürülebiliyor. `make_tour` yeni dünyada 15 dakikada bitmedi.
- Testler: `test/test_world.py` (format, LiDAR yüksekliği, depo–başlangıç mesafesi, iki robotun
  her konuma ulaşabilirliği, viraj yarıçapı, kapı genişliği, kayıtlı SDF'nin güncelliği).
- Taşınmayan dosyalar (eski koordinatlar): `closures.yaml`, `speed_zones.yaml`,
  `pedestrians.yaml`, `bays.yaml` (Görev 3), `mapping_tour.yaml`, `maps/campus.pgm` (Görev 2).
  → 2026-12-12'de taşındı (aşağıda).

### 2026-12-12 — Görev 1: ekip dosyaları yeni dünyaya taşındı, ilk uçtan uca deneme (dal `gorev1-dunya/kampus-plani`)

- **Yedek:** değişen ekip dosyalarının şematik dünyadaki hâlleri `legacy/schematic_world/`
  altında, depodaki yollarıyla birebir (`COLCON_IGNORE`: derlenmez). Geri dönüş komutu oradaki
  README'de; aynı içerik git'te `202c921`. Ekip kararına göre biri silinir.
- **Görev 3 (kimlikler aynı, yalnız koordinatlar):** `closures.yaml`, `speed_zones.yaml`,
  `pedestrians.yaml`, `bays.yaml`; `test_barriers.py` depo duvarını artık
  `campus_layout.yaml`'dan okuyor. Yeni yerler ve denetim: [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.5.
- **Görev 2:** `make_tour` büyük dünyada bitmiyordu → `tour_planner` görünürlüğü yalnız ışınların
  çevresinde, erişilebilirliği `ndimage.label` ile hesaplıyor (eski dünyada birebir aynı sonuç,
  22 s → 6 s); `make_tour --max-points`. `mapping_tour.yaml` yeniden üretildi: robot başına 60
  nokta, heavy yüzeylerin %65'ini, agile %46'sını görüyor (4.5 dk, 1.5 GB). `map_quality
  --plan-resolution`; `maps/campus.*` 0.10 m plan haritası (SLAM koşusu değil).
- **Testler:** navigation 47, slam 39, gazebo 11 geçti; `ament_flake8` temiz.
- **Uçtan uca, kayıtlı harita + AMCL** (`localization:=true`, demo senaryosu, headless, bu dizüstü,
  RTF 0.2–0.65): agile **6/6** durak (0.70 m kapıdan kafe bahçesi dahil), heavy **5/6**
  (mühendislik ve kütüphane teslim; yemekhaneye planlayıcı yol bulamadı). 15 hedef, ~1 km yol,
  0 çarpışma, 3 ramak kala (agile, en yakın 0.04 m). CSV: [results/2026-12-12_gorev1_e2e_kayitli_harita_nav_metrics.csv](results/2026-12-12_gorev1_e2e_kayitli_harita_nav_metrics.csv).
- **Bulunan sorunlar** (aşağıda bilinen sorunlar 12–15):
  - heavy → yemekhane: SmacPlanner2D `max_iterations` 1 M'de duruyor (yamaçtaki sürülemeyen alan
    doğrudan hattı kesiyor, A* geniş alan tarıyor). Simülasyonsuz ölçüm, aynı harita ve costmap:
    4 M ile kütüphane → yemekhane 249.7 m 1.4 s'de, depo → yemekhane 287.7 m 1.35 s'de bulunuyor.
    Simülasyon yükünde önce 2 s süre sınırına takılıp "no valid path found" diyor. Öneri
    (Görev 3, `nav2_template.yaml`): `max_iterations: 4000000`, `max_planning_time: 5.0`.
  - İlk AMCL denemesinde `robot_obstacle_scan` açılışta takıldı (süreç canlı, yayın yok) →
    `collision_monitor` "invalid source" ile iki robotu depoda durdurdu. Aynı düğümün ikinci
    kopyası başlatılınca robotlar yürüdü. Tekrar denemede açılış kopyası, yayıncı bazında kontrol
    edilen ilk 25 dk boyunca yayın yaptı (yedek kopya yine açıktı). Aralıklı, nedeni bulunamadı.
  - agile Kare Blok yolunda (7.3, −130.3) çit ucu ile merdiven arasındaki ~1.0–1.3 m boşlukta U
    dönüşü yapamadı (RPP "collision ahead"); üçüncü denemede 14 kurtarma ile geçti. Dünyada çit
    ile bina/merdiven arasında 1.3 m'den dar 90 nokta var → üreteçte dar boşlukları kapatmak (Görev 1).
  - SLAM modu (haritalanmamış dünya, birleşik harita 0.05 m'de 42 M hücre): ~6 GB bellek, iki
    planlayıcı da %100 CPU; heavy yalnız ilk hedefini (9.4 m) yaptı, agile depoda kaldı; uzak
    hedeflerde "no valid path", `clear_entirely_global_costmap` zaman aşımı. CSV:
    [results/2026-12-12_gorev1_e2e_slam_nav_metrics.csv](results/2026-12-12_gorev1_e2e_slam_nav_metrics.csv). Bu dizüstünde önce haritalama, sonra kayıtlı haritada teslimat.

### 2026-12-17 — Görev 1: dünya Güney Meydan çevresine küçültüldü, yürüyen insanlar (dal `gorev1-dunya/kampus-plani`)

- **Küçük dünya (ekip kararı):** pencere x −100…90, y −80…100 m (190 × 180 m, eskisinin %33'ü;
  ilk hâli x −80'den başlıyordu, aşağıda). Kenara taşan binalar, duvarlar ve merdivenler
  kırpılıyor. `engineering` → Rektörlük, `dining_hall` → 1. Erkek Yurdu, `kare_blok` → Kreş
  (adlar aynı). Ayrıntı ve karşılaştırma: [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.6.
- **Yedek:** geniş dünyanın değişen dosyaları `legacy/wide_world/` altında (`8f5a0d2` ile bayt
  bayt aynı, depo büyümez); geri dönüş README'de.
- **Yürüyen insanlar (ROADMAP 5.1):** `campus_delivery_gazebo`'da Gazebo sistemi
  `pedestrian_walker.cc`, CC0 insan modeli ve `pedestrians.launch.py`. `pedestrians.yaml`'daki
  her yaya yürüme animasyonlu bir insan; dikkatli/dikkatsiz davranış `pedestrian_sim` ile aynı,
  `/pedestrians/poses` yayımlanıyor. Görev 3'ün `pedestrians.launch.py`'si varsayılan olarak
  bunu başlatıyor (`actors:=false`: eski silindirler); `pedestrian_sim.py` değişmedi.
- **Görev 3'ün dosyaları:** `pedestrians.yaml` 14 yaya (ilk beşi yerinde, `ped_6` yeni
  `dining_hall`'a, 8 yeni), `closures.yaml` `east_walkway` ve `speed_zones.yaml`
  `dining_hall_entrance` yeni durakların yanına, `launch/pedestrians.launch.py` (yukarıda).
- **Görev 2'nin dosyaları:** plan haritası (1920 × 1820, 3.5 MB) ve haritalama turu yeniden
  üretildi: heavy yüzeylerin %81'ini, agile %79'unu 60'ar noktada görüyor (x −80 penceresinde
  heavy %90'ı 53 noktada görüyordu; genişleyen alan için 60 nokta yetmiyor, `--max-points`
  Görev 2'nin kararı).
- **Testler:** gazebo 15 (yeni `test_pedestrians.py`: insan SDF'i, model, her yaya yolunun
  duvar/çit/bina/ağaçtan ≥ 0.75 m uzakta olması), navigation 49, slam 41 geçti; değişen Python
  dosyalarında `ament_flake8` temiz. tasks: 31 geçti, `test_flake8` `test_mobile_depot.py:295`'teki
  eski bir boş satır uyarısıyla düşüyor (bu değişiklikten önce de vardı, Görev 4).
- **Uçtan uca, kayıtlı harita + AMCL, 14 yaya** (dört koşu, ayrıntı [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.6):
  son koşuda agile 5/6, heavy 4/6 durak, 2 çarpışma (yayalardan uzakta), robotlar yayalara
  çarpmadı. İlk koşularda bulunan yaya–robot karşılıklı beklemesi (160 s) yayanın 8 s sonra geri
  dönmesiyle giderildi (en uzun durma 12 s). CSV: [results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv](results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv).
- **Bulunan sorun** (bilinen sorun 16): heavy batı yolunda, göbekli kavşak çevresinde her koşuda
  AMCL konumunu kaybediyor (gerçek konum kaydıyla doğrulandı: hata 1 → 6 m, sonra 37–47 m'lik
  yanlış sıçrama; robot devrilmedi, yakında yaya yok). Bölge haritada tenhaydı; ilk tahmin
  batıdaki binaların dışarıda kalmasıydı (aşağıda: asıl eksik kenarda atılan merdiven ve duvardı,
  düzeltildi, ama konum kaybı sürüyor). agile kafe kapısında 1–1.5 m konum hatasıyla iki
  koşuda geçemedi.
- **Aynı gün, batıya genişletme:** üreteç pencere kenarına değen duvar ve merdivenleri atıyordu
  (batı yolunun yanındaki 3 merdiven ve 1 duvar dünyada da haritada da yoktu). `build_layout.py`
  artık kenarda kırpıyor; pencere batıya 20 m açıldı (x −100, 190 × 180 m). Konumlar, yayalar ve
  bölgeler yerinde; plan haritası ve tur yeniden üretildi. Testler: gazebo 15, navigation 49, slam
  41 geçti.
- **5. koşu** (x −100): agile 6/6, heavy 1/6, 0 çarpışma; heavy aynı yerde yine kayboldu.
  **6. koşu** (heavy AMCL'de `recovery_alpha_slow: 0.001`, `recovery_alpha_fast: 0.1`,
  `max_beams: 120`, çalışırken verildi, dosya değişmedi): agile 6/6, heavy 2/6 (Rektörlük'e
  teslim etti, dönüşte kayboldu), 0 çarpışma. O yolda AMCL tahmini gerçek yolun %83–97'si kadar
  ilerliyor; heavy'nin odometrisi yolu kısa ölçüyor olabilir (robot aşamasında ölçülecek).
  Ayrıntı [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.6, ekibe not
  [gorev1_ekibe_notlar.md](gorev1_ekibe_notlar.md).

### 2026-12-18 — Görev 2: heavy'nin batı yolunda kaybolması çözüldü, AMCL `max_beams` 360 (dal `gorev2-slam/amcl-isin-sayisi`)
- **Sorun:** bilinen sorun 16. heavy depodan Rektörlük'e giden batı yolunda AMCL'i kaybediyordu; yeni dünyada (Panther) tekrar üretildi: AMCL heavy'yi (−117, 24)'e attı, hedef düştü.
- **Yöntem:** heavy, AMCL yerine Gazebo gerçek pozundan üretilen `map → heavy/odom` ile (kusursuz konum) depo → Rektörlük → depo sürüldü ve LiDAR, odometri, IMU, GNSS, gerçek poz kaydedildi (bag, 10 dk). AMCL ayarları bu **aynı kayıt** üzerinde çevrimdışı oynatılıp `localization_error` ile ölçüldü; böylece her ayar aynı veriyle karşılaştırıldı (robotun yolu ayara bağlı değil).
- **Sonuç** (RMSE / en büyük hata / 1 m'den büyük hata süresi; her ayar 2 kez, sonuçlar aynı):

| Ayar | RMSE | En büyük | > 1 m | AMCL CPU |
|---|---|---|---|---|
| eski: `max_beams` 60 | 39 m | 121 m | 134 s (kayboldu) | %5.5 |
| `recovery_alpha_slow/fast` 0.001 / 0.1 | 46 m | 93 m | 187 s | |
| `alpha1`, `alpha3` 0.5 | 36 m | 103 m | 136 s | |
| `max_beams` 180 | 7.6 m | 51 m | 5 s | |
| **`max_beams` 360 (seçilen)** | **0.30 m** | **0.81 m** | **0 s** | **%5.6** |
| `max_beams` 720 | 0.30 m | 0.83 m | 0 s | %6.5 |
| `z_hit` 0.9, `z_rand` 0.1, `sigma_hit` 0.1 (60 ışın) | 0.35 m | 1.00 m | 0 s | %4.5 |

- **Canlı doğrulama** (360 ışın, kayıtlı harita + AMCL, iki robot aynı anda; `bringup.launch.py` ile, yani yayasız — Görev 1'in koşularında 14 yaya vardı): heavy Rektörlük'e gitti ve döndü (2/2 hedef), RMSE 0.31 m, batı yolunda en çok 0.70 m. agile kafe kapısından geçip kafeye ve kütüphaneye ulaştı (2/2); kapının 6 m çevresinde konum hatası en çok 0.32 m, yan hata ortalama 0.05 m. agile'ın kalan iki hedefi, koşunun sonunda makinenin ağ bağlantısı koptuğu için sayılmadı (Gazebo "Network is unreachable").
- **Değişen:** yalnız `campus_delivery_slam/config/amcl.yaml` `max_beams: 360` (gerekçesi dosyada). Testler: 60, 0 hata.
- Karar ve gerekçe: [gorev2_kararlar.md](gorev2_kararlar.md) K13.

### 2026-12-18 — Görev 1: robotlar Panther ve Jackal gövdeli, GNSS, 0.80 m kapı (dal `gorev1-robot/panther-jackal`)

- **Robotlar** ([ROBOTLAR.md](ROBOTLAR.md)): heavy Husarion Panther gövdesi ve arazi tekerlekleri
  (0.81 × 0.85 m, 55 kg), agile Clearpath Jackal gövdesi (0.51 × 0.43 m, 18.4 kg, 4 tekerlek).
  Meshler ve ölçüler üreticilerin açık tanımlarından (Apache-2.0, BSD-3), lisansları
  `meshes/` altında; sürüş (DiffDrive) ve sensörler bizim. Adlar, konular, çerçeveler aynı.
  Kutu robotlar `legacy/box_robots/`.
- **GNSS:** iki robotta `/<ns>/gps/fix`; dünyaya meydanın enlem/boylamı ve NavSat sistemi eklendi.
- **Kafe kapısı 0.80 m** (ekip kararı; agile genişledi, heavy yine sığmıyor). Plan haritası ve tur
  yeniden üretildi; her durağa iki robot da ulaşıyor (bahçeye yalnız agile).
- **Odometri ölçümü:** düz giderken tekerlek odometrisi gerçek yolla aynı (1.000); dönüşte etkin aks
  aralığı ölçülüp ayarlandı (heavy 1.00 m, agile 0.53 m; dönüş oranı 0.994–1.002).
- **Ekip dosyaları (yalnız ölçüler):** Görev 3 `robots.yaml`, `test_template.py`, `closures.yaml`,
  `interfaces/navigation.md`; Görev 2 `test_robot_specs.py`, `tour_planner.py` açıklaması, plan haritası
  ve tur.
- **Testler:** gazebo 15, navigation 49, slam 41 geçti; tasks'taki `test_flake8` eski uyarı (değişmedi).
- **Uçtan uca** (kayıtlı harita + AMCL, demo, 14 yaya): agile 6/6, heavy 5/6 durak (Rektörlük
  kaçtı). heavy batı yolunda yine konum kaybetti. Gerçek tarama ile harita karşılaştırması: harita
  doğru, ama orada 720 ışından yalnız 45–71'i bir şeye çarpıyor; `max_beams: 60` ile AMCL'e 3–6
  ölçüm kalıyor → bilinen sorun 16. heavy yemekhane durağında bir yayayla tıkandı, 6 temas → bilinen
  sorun 17. CSV: [results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv](results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv).

### 2026-12-18 (akşam) — Görev 1: sunum eklentileri: sokak eşyaları, ikinci dar geçit, kargo sepetleri, RViz (dal `gorev1-dunya/sunum-eklentileri`)

- **Dünya** ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.7, ekip kararı: birebir kampüs olmak zorunda
  değil): `tools/street_furniture.py` 66 lamba direği, 40 bank, 20 çöp kutusu, 55 çim ağacı
  yerleştiriyor. Yol, patika, durak, yaya rotası ve kapanabilir bölgelerden uzak; yeni dar boşluk
  açmıyor. Eşyasız dünya `legacy/no_furniture_world/`.
- **İkinci dar geçit:** uzun merdivenle 1. Erkek Yurdu arasındaki koridoru dik kesen çitte 0.84 m
  kapı. Planlayıcı: agile kapıdan 8.1 m, heavy dolaşarak 51.1 m. İlk deneme (iki merdiven arasında
  çapraz dikme sırası, 0.80 ve 0.84 m) agile'ı takıyordu; kaldırıldı.
- **Kargo sepetleri** ([ROBOTLAR.md](ROBOTLAR.md) §7): koli dolu sepetler, yalnız görsel, hiçbir
  LiDAR görmüyor (görünürlük bayrağı + LiDAR maskesi; arka ışınlarda ölçüldü). Kütle aynı.
  Sepetsiz robotlar `legacy/no_basket_robots/`.
- **RViz:** `campus_markers.py` (`sim.launch.py` açıyor): durak/bina adları, yükleme noktaları,
  dar geçitler, kapanabilir bölgeler, robot etiketleri (durum, taşınan koli, sıradaki durak),
  yayalar, teslimat planları. Ortak RViz ayarına 3 ekran eklendi. TF zinciri denetlendi: LiDAR'lar
  yerden 0.512 m (heavy) ve 0.293 m (agile).
- **Ekip dosyaları:** Görev 2'nin plan haritası ve turu yeniden üretildi (heavy %84.4, agile
  %75.9); ortak `campus_delivery.rviz`; INTERFACES.md'ye `/campus/*` ve `/<ns>/gps/fix`.
- **Testler:** gazebo 17 (yeni: kapı aralığı, eşyaların duraklara ve yaya rotalarının banklara
  uzaklığı), navigation 49, slam 41 geçti; tasks'taki eski `test_flake8` uyarısı değişmedi.
- **Denemeler:**
  - Uçtan uca (dikme sırasıyla, durduruldu): heavy batı yolunda yine kayboldu (gerçekte
    (−59.7, −6.9), AMCL (−78.8, 33.6); bilinen sorun 16, lambalar yetmedi). agile kafeye giderken
    dikmelerde takıldı.
  - Kapı denemeleri (agile, AMCL, 3 gidiş-dönüş): koridor kapısını ve kafe kapısını 4 denemenin
    2'şer kezinde geçti → bilinen sorun 18.
  - Simülasyon hızı bu dizüstünde gerçek zamanın ~0.5'i (önceki koşu 0.5–0.9).

### 2026-12-18 — Görev 3: yeni dünya ve robotlara göre final düzeltmeleri (dal `gorev3-nav/final-duzeltmeler`)
- **Birleştirme:** Hüseyin'in PR #15, #16, #17'si `main`'de (dünya, Panther/Jackal, sokak eşyaları). Açık kalan PR #11
  (Görev 1 sahipliği + WSL2 KT0 notu) bu dala birleştirildi. PR #14 (dağıtım merkezi `bays`) artık gereksiz:
  aynı değerler `campus_layout.yaml`'da zaten var, Hüseyin kapatabilir.
- **Bilinen sorun 12 (planlayıcı):** SmacPlanner2D `max_iterations` 4 M, `max_planning_time` 5 s (K17).
- **Bilinen sorun 13 (`robots_scan` takılması):** `collision_monitor`'da `robots` kaynağı `source_timeout: 0.0`
  (Jazzy'de bu kaynak "invalid source" saymaz, LiDAR kaynağı 1 s ile korur); `robot_obstacle_scan` zamanlayıcısı duvar
  saatinde, kendi TF'i yokken de boş tarama yayınlıyor ve logluyor (K18).
- **Bilinen sorun 17 (yayayla tıkanma):** kendi BT'miz `behavior_trees/navigate_to_pose_pedestrian_aware.xml`:
  kurtarma sırası temizle → 5 s bekle → 0.3 m geri → 5 s bekle → dön (varsayılanda önce dönüyordu) (K16).
- **Bilinen sorun 18 (dar kapılar, Görev 3 tarafı):** `gates.py` kapıları `campus_layout.yaml` duvarlarından buluyor
  (`campus_markers.py` ile aynı kural); `plan_executor` `narrow_only` durağın (`garden_cafe`) önüne kapının 1.5 m
  dışında kapıya dönük, arkasına 1.5 m içinde dışarı dönük poz ekliyor (`gate_approach:=false` ile kapanır; bu
  pozlar `missed_stops`'a girmez). İki kapıya %35 yavaş bölge (`garden_gate`, `dorm_corridor_gate`) (K15).
- **Belgeler:** `gorev3_kararlar.md` K15–K18 ve eski ölçüler (footprint, LiDAR yüksekliği, bays) güncellendi;
  `interfaces/navigation.md` §3 (kapı pozları), §5, §6, §8, §9b.
- **Testler (cloud, ROS'suz):** yeni `test_gates.py` (kapılar, pozların duvardan uzaklığı, kapı yavaş bölgeleri) ve
  `test_template.py` ekleri geçti; flake8/pep257 temiz.
- **Ubuntu (sevde'nin makinesi, ayrı klasör `~/claude/final_ws`):** build 7/7; `colcon test` 158 test, 1 hata (eski
  Görev 4 E302, `test_mobile_depot.py:295`), navigation 60/60. Başsız açılış (`localization:=true`): iki `bt_navigator`
  aktif ve yeni BT'yi hatasız yükledi, `max_iterations` 4 M, `robots.source_timeout` 0.0, iki `robots_scan` 10 Hz,
  `plan_executor` "gate approach for garden_cafe" yazdı; agile'a kafe planı `garden_cafe:gate_in -> garden_cafe` olarak
  gitti, robot yola çıktı. Makine yükü yüksekti (~0.25 m/s), kapıya varmadan durduruldu: kapı geçişi henüz ölçülmedi.
- **Simülasyon testleri (2026-12-18, `~/claude/final_ws`, başsız, kayıtlı harita + AMCL, RTF ~0.3–0.5; robotlar
  test yerine ışınlanıp `initialpose` verildi, başta AMCL–Gazebo farkı < 0.3 m). Üç tur, her turdan sonra düzeltme:**

  | Test | Önce | 1. tur | 2. tur | 3. tur (son, `1de154b`) |
  |------|------|--------|--------|------------------------|
  | Kafe kapısı girişi (agile, plan_executor) | 2/4 | 3/4 | 3/3 | **4/4**, temas 0, en az boşluk 0.12–0.14 m |
  | Kafe kapısı çıkışı | — | 0/3 (kapıda çapraz takılma) | 3/3 | **4/4**, temas 0 |
  | Koridor kapısı (agile, `navigate_to_pose`) | 2/4 | 2/4 | 4/4 kapıdan, 3/4 hedef, 2 kez 48 m dolaşma | **4/4**, dolaşma 0, 1 hafif temas (0.01 m) |
  | heavy → yemekhane, yayalar açık | ~100 s kilit, 6 temas | 2/2 vardı, kilit yok, 3 temas (bekle → geri sırası çalıştı) | — | — |
  | `robot_obstacle_scan` öldürülünce | robotlar durur | durmadı, yeniden başlayınca 10 Hz | — | — |

  - 1. turdan sonra: çıkışa da düz geçiş (iki poz). 2. turdan sonra: agile payı 1 cm, `gate_clearer`. 3. turdan önce:
    `gate_clearer` açılış hatası (`self.clients` rclpy'de salt okunur) ve `default_server_timeout` 20 → 200 ms
    (yük altında planlayıcı 20 ms'de kabul edemeyince hedef kurtarmasız düşüyordu; 2. turda 6, 3. turda 1 kez).
  - Kalanlar: koridorda A→B yönü zor (13–15 kurtarma, 1 hafif temas); yemekhanede yaya teması (yaya robota yürüyor,
    Görev 1 yaya rotası önerisi açık); `gate_clearer` her temizlikte filtrelerin yeniden abone olduğunu logluyor
    (zararsız). Yük altında `ros2 topic pub --once` ile gönderilen planlar ara sıra kayboldu (test düzeni).
  - Dosyalar sevde'nin makinesinde: `~/claude/final_ws/results_2026-12-18/` (CSV + loglar).

### 2026-12-19 — Görev 2: yeni dünyada SLAM kayması (dal `gorev2-slam/slam-kayma`)
- **Yöntem:** robot Gazebo'nun gerçek pozuyla (`map → <ns>/odom` gerçek konumdan) sürülüp kaydedildi; slam_toolbox aynı kayıt üzerinde farklı ayarlarla çevrimdışı oynatıldı ve gerçek pozla karşılaştırıldı. Sürüş aynı kaldığı için farklar sadece SLAM ayarından geliyor. Oynatma deterministik: aynı kayıt aynı sonucu veriyor.
- **heavy** (depo → Rektörlük → depo): SLAM RMSE 0.21 m, harita IoU 0.67; tarama eşleştirmesi odometriyi düzeltiyor (sadece odometri 0.33 m). `use_scan_barycenter` kapalı fark yaratmadı.
- **agile** (doğu kampüs, 14 nokta + dönüş): SLAM 0.68 m, sadece odometri 0.34 m; yani tarama eşleştirmesi bozuyordu. Neden: 12 m LiDAR'ın ışınlarının açık yollarda ~%9'u bir şeye çarpıyor (heavy'de %52); hata yol boyu yönünde. **Düzeltme:** odometriden sapma cezası `angle_variance_penalty` 1.0 → 0.3, `distance_variance_penalty` 0.5 → 0.1: agile 0.16 m, IoU 0.27 → 0.79; heavy 0.23 m (değişmedi). 13 ayarın tablosu: [gorev2_kararlar.md](gorev2_kararlar.md) K14, [results/2026-12-19_gorev2_slam_ceza_tekrar_oynatma.csv](results/2026-12-19_gorev2_slam_ceza_tekrar_oynatma.csv).
- **`mapping_tour`:** 3 denemede geçilemeyen nokta artık atlanıyor (önceden tur bitiyordu); tur robotun spawn pozunda bitiyor (döngü kapatma için, K15). `run_slam_experiment.sh` tur süresi `TOUR_TIMEOUT` (varsayılan 1 saat; 20 dk gerçek ölçekli kampüse yetmiyordu). SLAM ve birleşik harita 0.10 m (0.05 m'de planlayıcı uzak hedefe yol bulamıyordu, sorun 15).
- **Canlı haritalama koşusu (iki robot, 80 dk, yayalar kapalı):**

| | önceki (2026-12-18, 0.10 m) | bu koşu |
|---|---|---|
| agile SLAM RMSE | 5.3 m (2. noktada tur bitti) | **0.72 m** (en çok 1.18 m) |
| heavy SLAM RMSE | 0.96 m | 1.09 m (en çok 1.88 m) |
| IoU heavy / agile / birleşik | 0.36 / 0.07 / 0.27 | 0.28 / 0.19 / 0.24 |

  agile'ın kayması büyük ölçüde gitti, ama turu ilerlemedi: 61 noktanın 2'sine ulaştı. 2. noktaya (18.6, 95.6) giderken doğuya kadar gidip geri döndü, sonra kampüsün batısında dolaştı (Nav2 "Failed to make progress" ×11); bu noktaya yol olup olmadığına ayrıca bakılmalı (`make_tour` noktası çitin arkasında olabilir). heavy'ninki gitmedi: hata ilk 12 dakikada 0.3 m'nin altında, Güney Meydan'ı kuzeyden güneye geçerken (x ≈ −10…−36) 1.2 m'ye çıkıyor; bu bölge kayıtlı sürüşte yoktu. 35. noktadan sonra heavy Mühendislik binasının yanında "Start occupied" ile kaldı (haritadaki kaymış duvar robotun üstüne düştü), son 25 nokta atlandı. IoU düşük çünkü doğu yarı az gezildi (kapsama 0.29) ve heavy'nin güney haritası kaymış. Harita: [results/2026-12-19_gorev2_yeni_dunya_slam_vs_referans.png](results/2026-12-19_gorev2_yeni_dunya_slam_vs_referans.png).
- **heavy'nin meydandaki kayması (sorun 19), kayıtlı sürüş:** heavy gerçek pozla meydanı kuzeyden güneye geçip geri döndü (26 dk). Aynı kayıtta eski ayar (0.5 / 1.0) RMSE 0.50 m, en çok 0.94 m, IoU 0.52 (canlıdaki kaymayla aynı yerde büyüyor); **K14 ayarı 0.15 m, en çok 0.42 m, IoU 0.76**. Sadece odometri 0.47 m, döngü kapatma kapalı 0.25 m. Yani meydandaki kaymayı da K14 ayarı çözüyor; canlı koşuda yine 1.2 m olmasının nedeni ayar değil.
- **Canlıdaki fark neden?** Aynı kayıt 4× ve 6× hızlı oynatılınca sonuç değişmedi (0.15 m), 10× hızlı oynatılınca 0.54 m, en çok 1.26 m oldu. SLAM tarama işlemeye yetişemeyince taramaları atlıyor; seyrek tarama da kaymayı büyütüyor (agile'da `minimum_travel_distance` 1 m: 3.0 m). Canlı koşuda Gazebo, iki Nav2, iki SLAM ve birleştirici aynı dizüstünde çalışıyordu (CPU 94 °C). Bu güçlü bir ipucu ama kanıt değil: canlı koşudaki işlenen tarama sayısı ölçülmedi. **Öneri:** haritalamayı robot robot yapmak (`mapping_tour --ros-args -p robots:="['heavy']"`, sonra agile) ya da daha güçlü bir bilgisayarda iki robotla.
- **agile'ın turu neden ilerlemedi:** eski turun 7 noktası (2., 3., 5., 6., 9., 16., 41.) sadece ~0.5 m'lik boşluklardan geçilerek ulaşılabiliyordu. `make_tour` bir boşluğu robotun ayak izi (0.45 m) sığıyorsa geçilebilir sayıyordu, Nav2 ise geçemiyor. `make_tour` artık boşluğun her yanında 0.1 m pay istiyor (`--reach-margin`). Yeni tur 60'ar nokta; hepsi bu payla ulaşılabilir. Görme oranları: heavy %89 (eski %84), agile %73 (eski %76, ulaşılamayan noktalar dahil). Not: commit mesajında agile'ın eski oranı yanlışlıkla ~%90 yazıyor; doğrusu %76.
- **Test altyapısı notu (ekip için):** tam bringup'ı `ROS_LOCALHOST_ONLY=1` (ya da `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`) ile açmayın. Fast DDS bu modda ~32 katılımcıdan fazlasını bulamıyor (30 düğüm çalıştı, 50 düğüm çalışmadı); bringup ~50 süreç. Geç açılan düğümler (ör. `traffic_manager`) veri alamıyor, agile hiç hareket etmiyor. `kill -9` sonrası `fastdds shm clean`.
- **Sıradaki (Görev 2):** heavy'yi meydandan geçirerek kaydetmek ve meydandaki kaymayı aynı yöntemle çözmek; sonra yeni haritalama. Teslimat için önerim değişmedi: kayıtlı harita olarak plan haritası (`maps/campus.yaml`, sorun 9), SLAM haritası rapor ve doğruluk ölçümü için.

### 2026-12-20 — Görev 2: uzun turda SLAM, canlı kayma, yayalı sunum senaryosu (dal `gorev2-slam/slam-kayma`)
- **Uzun tur, kayıtlı sürüş:** iki robot yeni turu (60'ar nokta) Gazebo'nun gerçek pozuyla sürüldü ve kaydedildi (90 dk). heavy 60 noktanın 57'sine ulaştı. agile 7. noktadan sonra doğu sınırında (89.4, 53.2) Nav2 "collision ahead" ile kaldı; kaydın agile kısmı kullanılamadı.
- **heavy'nin tam turunda 6 SLAM ayarı** (çevrimdışı, aynı kayıt): K14 ayarı RMSE **0.20 m**, en çok 0.54 m, IoU **0.73**; eski ayar (0.5 / 1.0) 0.28 m, IoU 0.55; döngü kapatma kapalı 0.22 m. Daha seçici döngü kapatma (`loop_match_minimum_response_coarse` 0.5, `_fine` 0.6) heavy'de 0.15 m / IoU 0.81 verdi, ama agile'ın kaydında kötüleştirdi (0.16 → 0.19 m, son hata 0.53 m); eklenmedi. Tablo: [results/2026-12-20_gorev2_uzun_tur_slam_ayarlari.csv](results/2026-12-20_gorev2_uzun_tur_slam_ayarlari.csv).
- **Birleşik SLAM haritası:** heavy'nin tam turu + agile'ın doğu kaydı (2026-12-19), K14 ayarıyla, bilinen spawn pozlarıyla birleştirildi: **IoU 0.74** (batı 0.72, doğu 0.83), duvarlara ortalama uzaklık 0.12 m, kapsama %38 (güneydoğu gezilmedi). Harita: [results/2026-12-20_gorev2_birlesik_slam_haritasi.png](results/2026-12-20_gorev2_birlesik_slam_haritasi.png). agile'ın güneydoğu kaydı da denendi, ama o kayıtta SLAM 2.3 m kaydı ve birleşik haritayı bozdu (IoU 0.66); eklenmedi.
- **Canlı haritalama, heavy tek başına** (`SEQUENTIAL=1 SEQ_ROBOTS=heavy`, ham veri de kaydedildi): 37 dk'da 42 nokta, SLAM RMSE 0.98 m, en çok 1.82 m; harita IoU 0.28. Kayma Güney Meydan'dan önce, batı yolunda başlıyor.
- **Canlıdaki fark işlemci değil** (2026-12-19'daki tahmin yanlıştı): canlı koşunun ham verisi çevrimdışı oynatılınca da SLAM ~1 m kayıyor (0.93–1.27 m). Aynı veride 6 ayar denendi (eski ceza, yalnız açı cezası, seçici döngü, geniş döngü arama, ince arama, `minimum_travel` 0.15): hiçbiri 0.78 m'nin altına inmedi. Ayrıca bu veride sonuç oynatma hızına bağlı (1× 0.93 m, 3× 1.27 m), yani ayarlar arasındaki 0.3 m'den küçük farklar anlamlı değil. Kayıtlı sürüşle canlı sürüş arasındaki fark (rota, hız, kurtarma hareketleri) bulunamadı. Yön (yaw) hatası iki veride de 0.5–1.6°.
- **Sunum senaryosu, yayalı** (`bringup localization:=true` + `scenario.launch.py` demo, 6 kargo isteği, 60. s'de meydan kapanıyor, 30 dk): AMCL konum hatası **heavy RMSE 0.30 m (en çok 0.67 m), agile 0.29 m (en çok 1.42 m, 2. dakikada (−22, 85))**, yön hatası 1.1° / 1.7°. 6 teslimin 4'ü yapıldı (engineering, library, kare_blok, garden_cafe). agile albert_long_hall'a giderken yurt koridoru kapısında (47.8, −15.0) 7 dk "collision ahead" ile kaldı ve plan başarısız oldu; o sırada konumu doğruydu (hata 0.12 m), yani Nav2 / dar kapı konusu (sorun 18). heavy'nin son teslimi (dining_hall) 30 dk'ya yetişmedi (meydan kapanınca 58 yeniden planlama). **2. koşu (45 dk):** heavy 3 teslimin hepsini yaptı; agile yine aynı kapıda (47.8, −14.9) takıldı → 6'da 5. AMCL heavy 0.32 m, agile **0.48 m** (en çok 1.71 m): agile kafe bahçesinde (68.5, −28) teslimden sonra ~2 dk 1 m'nin üstüne çıktı (çit içinde az yüzey), sonra düzeldi. Not: simülasyon gerçek zamandan yavaş (~0.6×), 45 dk duvar saati ≈ 27 dk sim.
- **Teslimat için önerim değişmedi:** kayıtlı harita olarak plan haritası (`maps/campus.yaml`) ve AMCL; SLAM haritası rapor ve doğruluk ölçümü için.
- **Araç:** `run_slam_experiment.sh` için `SEQ_ROBOTS` (ör. `SEQUENTIAL=1 SEQ_ROBOTS=heavy`).

### 2026-12-20 — Görev 1: yurt koridoru kapısı 0.84 → 1.80 m (dal `gorev1-dunya/koridor-kapisi-genis`)
- **Neden:** Görev 2'nin iki yayalı sunum koşusunda da agile bu kapıda "collision ahead" ile takıldı ve teslim kaçtı.
- **Ölçüm** (başsız sim, kayıtlı harita + AMCL, yaya yok, kapıdan 8 m'lik gidiş gelişler): 1.30 m'de agile 4/4, heavy
  1/3 (kapının ağzında "collision ahead"); **1.80 m'de agile 4/4, heavy 4/4**, "collision ahead" 0. Bu yüzden 1.80 m seçildi.
- **Değişen:** `campus_design.yaml` (kapının iki duvarı), ondan üretilen yerleşim, dünya ve plan haritası; testler;
  RViz etiketi ("only agile" yalnız heavy'nin sığmadığı kapılarda). Eşyalar, konumlar ve haritalama turu aynı.
- **Bedeli:** yalnız agile'ın geçtiği yol bire indi (kafe bahçesi; ROADMAP 2.5). Eski dünya `legacy/narrow_corridor_gate/`.
- Tam sunum senaryosu yeni kapıyla henüz koşulmadı.

### 2026-12-20 (akşam) — Görev 1: "3 tur" senaryosunun yerleri, `start:=station` (dal `gorev1-dunya/senaryo-duraklari`)
- **Neden:** eski demoda duraklar uzak, koşu çok uzun sürüyordu. Ekip üç turluk, birbirine yakın duraklı bir senaryo seçti
  ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.8).
- **Eklenen:** `station` (iki `bays`), `square`, `square_north`, `parking_lot`, `library_back`, `cafe_front` (`demo: true`);
  `robots.<robot>.starts.station` ve `start:=station` (bringup, sim, localization). Engeller, eşyalar, plan haritası aynı.
- **Görev 4'e dokunan yer:** `delivery_candidates` `demo` yerlerini atlıyor, böylece rastgele modlar değişmedi.
- **Yaya düzeltmesi (bilinen sorun 17):** robota değen yaya artık geri çekilebiliyor (`pedestrian_walker.cc`); önce sonsuza kadar
  kilitleniyordu. `ped_6` ve `ped_10` robotların yolunu artık dik kesiyor.
- **Tam prova** (geçici betikle, 14 yaya, AMCL): 9/9 teslimat, 17:03 sim (37 dk duvar saati); AMCL RMSE heavy 0.24 m, agile
  0.27 m; yaya teması 5, üçü `ped_6`'nın o koşudaki yolunda. Son yoluyla 1. tur tekrarlandı: temas 0. Loglar:
  [results/2026-12-20_gorev1_3tur_prova_loglari.zip](results/2026-12-20_gorev1_3tur_prova_loglari.zip).

### 2026-12-21 (akşam) — Final koşu: Görev 4 yöneticisiyle tek tur (dal `final/gorev4-tek-tur`)
- **Ne:** Görev 4'ün 3 tur modu (`gorev4-gorev-atama/uc-tur-senaryosu`) main'e birleştirildi (tek çakışma `setup.py` config
  listesi). Rapor için 3 turun 3. turu `mobile_depot_manager` ile koşuldu: `config/mobile_depot_1tur.yaml`
  (heavy → library, agile → cafe_front + garden_cafe). Rapordaki 9/9 tam prova geçici betikle yapılmıştı; bu koşu betiksiz.
- **Koşu:** 14 yaya, plan haritası + AMCL, GNSS'siz robotlar, 4 pencere açık (RViz + 3 Gazebo istemcisi).
  **3/3 teslimat**, 504 s sim; buluşma 2:15, heavy 10 s, agile 42 s bekledi; çarpışma 0, agile kapıda 2 ramak kala (0.09 / 0.12 m).
- **Lokalizasyon** (görev penceresi): RMSE heavy 0.17 m (en çok 0.73), agile 0.23 m (en çok 0.92); yana hata 0.08 / 0.14 m;
  en büyük tepeler buluşmada (iki robot yan yana). agile `garden_cafe`'nin 10 m çevresinde 0.13 m (en çok 0.35).
- **Testler:** `campus_delivery_tasks` 46 geçti, 1 atlandı.
- Loglar: [results/2026-12-21_gorev4_tek_tur_loglari.zip](results/2026-12-21_gorev4_tek_tur_loglari.zip),
  şekil: [results/2026-12-21_gorev4_tek_tur_amcl_hatasi.png](results/2026-12-21_gorev4_tek_tur_amcl_hatasi.png).

### 2026-12-21 — Görev 1: GNSS robotlardan ve dünyadan çıkarıldı, 3 duraklı demo GNSS'siz test edildi (dal `gorev1-dunya/gnss-kaldir`)
- **Neden:** ekip kararı (son test, rapor verisi). GNSS 2026-12-18'den beri robotlardaydı ama hiçbir düğüm `/<ns>/gps/fix`'i
  kullanmıyordu; lokalizasyon GNSS'siz AMCL (Görev 2, K13).
- **Çıkarılan:** `common.xacro` `gnss` makrosu, heavy/agile antenleri (`gps_link`), `bridge_*.yaml` `/<ns>/gps/fix` köprüsü,
  `generate_world.py` NavSat sistemi ve `<spherical_coordinates>`; `south_campus.sdf` yeniden üretildi (başka fark yok).
  Eski hâller `legacy/gnss_robots/`. Ayrıntı: [ROBOTLAR.md](ROBOTLAR.md) §3.
- **Kontrol:** derleme temiz, paket testleri 175/175 (4 atlandı). Simde `gps`/`navsat` adlı ROS ve Gazebo topic'i 0,
  robot tanımlarında `gps_link` 0 (üç koşuda da).
- **Test:** `three_stop_demo` (3 duraklı demo), seed 11, 4, 294 (gece video çekimleriyle aynı durumlar); başsız,
  `localization:=true start:=station`, 14 yaya, `ground_truth.launch.py error:=true`. RTF ~0.45.

  | Seed | Duraklar (heavy; agile) | Teslimat | Demo süresi (sim) | AMCL RMSE heavy / agile (en çok) | Hareket hâlinde RMSE heavy / agile | Temas heavy / agile | Ramak kala heavy / agile |
  |---|---|---|---|---|---|---|---|
  | 11 | square; square_north, student_center | 3/3 | 6:13 | 0.28 (0.35) / 0.26 (0.52) m | 0.16 / 0.25 m | 1 / 0 | 1 / 0 |
  | 4 | library; cafe_front, garden_cafe | 3/3 | 6:52 | 0.20 (0.60) / 0.28 (0.78) m | 0.24 / 0.29 m | 0 / 0 | 0 / 2 |
  | 294 | dining_hall; square, albert_long_hall | 3/3 | 4:50 | 0.07 (0.24) / 0.28 (1.03) m | 0.11 / 0.29 m | 0 / 0 | 0 / 0 |

  Üç koşuda 9/9 teslimat. Seed 11'de heavy'nin meydana giderken 1 teması var (en yakın mesafe −0.16 m), aynı seed'in
  GNSS'li gece çekimlerinde temaslar agile'daydı (1 ve 2). heavy'nin seed 11 RMSE'si duruşta: teslimden sonra meydanda
  beklerken AMCL 0.31 m yanda kaldı (hareket hâlinde 0.16 m). GNSS'li gece çekimleri (aynı seed'ler, 4 ekran açık, RTF
  ~0.2): demo süreleri 5:51/6:04, 6:06/5:48, 4:44/4:50; GNSS'siz koşular seed 11 ve 294'te 0–22 s, seed 4'te 46–64 s
  daha uzun. GNSS zaten kullanılmadığı için fark beklenmiyordu; koşudan koşuya yayalar ve kurtarmalar değişiyor
  (her seed tek GNSS'siz koşu, istatistiksel karşılaştırma değil).
  Sonuçlar: [results/2026-12-21_gorev1_gnss_yok_sonuclar.csv](results/2026-12-21_gorev1_gnss_yok_sonuclar.csv),
  loglar (demo, nav_metrics, loc_error): [results/2026-12-21_gorev1_gnss_yok_loglari.zip](results/2026-12-21_gorev1_gnss_yok_loglari.zip).

## Bilinen sorunlar

| # | Sorun | Etki | Kimde |
|---|-------|------|-------|
| 1 | ~~heavy'nin LiDAR'ı (0.68 m) agile'ı (üst yüzey ~0.28 m) **görmüyor** → heavy agile'a çarpabilir~~ ✅ `robots_layer` ile çözüldü (dal `gorev3-nav/robot-awareness`) | — | Görev 3 |
| 2 | ~~İki robot aynı anda gidince yol verme yok~~ ✅ `traffic_manager`. Kalan: heavy'nin agile'ın **tam yolunda park etmesi** (heavy hedefini bitirmiş) durumunda agile etrafından dolaşmalı, dar geçitte dolaşamaz → Görev 4 park noktalarını yol dışına koymalı | düşük | Görev 3/4 |
| 3 | Bilinmeyen alanda plan (`allow_unknown`) → robot önce duvar arkasına plan yapıp sonra düzeltiyor; bahçe tam haritalanmadan heavy'ye "yol yok" cevabı garanti değil | orta | Görev 2/3 (önce haritala, sonra kayıtlı haritada çalış) |
| 4 | ~~heavy skid-steer kayması: kalibrasyon yaklaşık~~ ✅ 2026-12-18 ölçüldü: düz giderken odometri gerçek yolla aynı, dönüşte etkin aks aralığı iki robotta da ayarlandı ([ROBOTLAR.md](ROBOTLAR.md) §4) | — | Görev 1 |
| 5 | ~~Dünya şematikti~~ ✅ Gerçek ölçekli dünya ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6) ve ekip dosyaları taşındı (§6.5); 2026-12-17'de Güney Meydan çevresine küçültüldü (§6.6); eski hâller `legacy/schematic_world/`, `legacy/wide_world/`. Kalan: yeni dünyanın gerçek SLAM haritası | — | Görev 1 (+ Görev 2: harita) |
| 6 | CPU yükünde controller 20 Hz yerine ~12 Hz (NVIDIA ile tekrar ölçülmeli: `use_nvidia:=true`) | düşük | herkes |
| 8 | Birleşik `/map`'te sahte çapraz duvar çizgisi (heavy LiDAR'ı yere çarpıyor olabilir: hızlanırken öne yatma). 2026-12-18: heavy artık Panther gövdeli, LiDAR 0.68 m'den 0.51 m'ye indi; SLAM modunda yeniden bakılmadı | orta | Görev 2 (+ Görev 1: LiDAR yüksekliği/eğimi) |
| 9 | Uzun sürüşten sonra SLAM kayması 0.70 m bahçe kapısını haritada kapatıyor; agile garden_cafe'ye gidemiyor (uçtan uca test). 2026-12-09: agile'ın haritası doğu yarıda ~1 m kayıyor (çarpışmasız da) | orta | Görev 2 (kayıtlı harita + lokalizasyon) |
| 10 | ~~Test yayaları ışınlanan silindirler~~ ✅ yürüme animasyonlu Gazebo insanları (2026-12-17, [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.6). Kalan: insanların fiziği yok (robot itemez, LiDAR görür); dikkatli olanlar robot önünde durarak "kibar" davranıyor | düşük | Görev 1 |
| 11 | Dağıtım merkezi spawn noktalarına çok yakın; teleop'ta iki robot da köşesine çarptı. Çarpışma/teker kayması SLAM haritasını kalıcı kaydırıyor (bkz. 2026-12-07 deneyleri) → bilinen pozlu birleştirmede çift duvar. Gerçek ölçekli dünyada başlangıç noktaları depo köşelerinden ≥ 9 m uzakta (Görev 1, H2) | orta | Görev 2 (+ Görev 1: spawn/bina yerleşimi) |
| 7 | `planner_server` heavy→bahçe bazen `TIMEOUT (207)` döndürüyor (büyük harita + bilinmeyen alan); "yol yok" ile aynı anlam ama süre 2 s | düşük | Görev 3 |
| 12 | Gerçek ölçekli dünyada heavy yemekhaneye yol bulamıyor: SmacPlanner2D `max_iterations` (1 M) ve `max_planning_time` (2 s) yetmiyor; 4 M ile 1.4 s'de buluyor (2026-12-12). 🔧 2026-12-18: `max_iterations` 4 M, `max_planning_time` 5 s (dal `gorev3-nav/final-duzeltmeler`, K17) | yüksek | Görev 3 (`nav2_template.yaml`) |
| 13 | `robot_obstacle_scan` bir denemede açılışta takıldı → `collision_monitor` "invalid source" ile robotları durdurdu; aralıklı, nedeni bilinmiyor (2026-12-12). 🔧 2026-12-18: `robots` kaynağı `source_timeout: 0.0` (takılırsa robot durmaz), düğüm duvar saatiyle çalışıyor ve TF yokken de yayınlıyor (K18) | yüksek | Görev 3 |
| 14 | Çit ile bina/merdiven arasında 1.3 m'den dar boşluklar: geniş dünyada 90, küçük dünyada 32 (2026-12-17). Geniş dünyada agile Kare Blok yolunda böyle bir boşlukta U dönüşünde takıldı; o yer artık dünyanın dışında. 2026-12-18'de eklenen sokak eşyaları yeni boşluk açmıyor (yerleştirme kuralı, [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.7); eski 32'si yerinde | orta | Görev 1 (üreteçte dar boşlukları kapat) |
| 15 | ~~SLAM modunda birleşik harita 0.05 m'de 42 M hücre: planlayıcılar uzak hedefe yol bulamıyor~~ ✅ 2026-12-19: SLAM ve birleşik harita 0.10 m (dal `gorev2-slam/slam-kayma`); canlı haritalamada iki robot da uzak hedeflere plan yaptı | — | Görev 2 |
| 19 | Yeni dünyada SLAM canlı haritalamada ~1 m kayıyor (heavy tek başına da: RMSE 0.98 m, 2026-12-20). Gerçek pozla sürülen kayıtta aynı tur 0.20 m. CPU değil: canlı verinin çevrimdışı oynatılması da kayıyor; 6 ayar çözmedi. Teslimatta plan haritası + AMCL kullanıldığı için teslimatı etkilemiyor | orta | Görev 2 |
| 16 | ~~heavy batı yolunda AMCL konumunu kaybediyor~~ ✅ **Çözüldü (Görev 2, 2026-12-18):** `amcl.yaml` `max_beams` 60 → 360. Neden: o yolda 720 ışından ~45'i 20 m içinde bir şeye çarpıyor, 60 ışınla AMCL'e 3–6 ölçüm kalıyordu. Aynı kayıtlı sürüşte (depo → Rektörlük → depo) 60 ışın RMSE 39 m (kayboldu), 360 ışın 0.30 m (en çok 0.81 m); canlı koşuda heavy iki hedefe de ulaştı, RMSE 0.31 m, batı yolunda en çok 0.70 m. Kurtarma parçacıkları tek başına kötüleştirdi, odometri gürültüsü (alpha) değiştirmedi; GNSS gerekmedi ([gorev2_kararlar.md](gorev2_kararlar.md) K13) | ~~yüksek~~ | Görev 2 |
| 17 | heavy `dining_hall` durağına yaklaşırken, rotası durağın içinden geçen telefona bakan yaya `ped_6` ile ~100 s birbirini tıkadı; Nav2 kurtarma hareketlerinde 6 temas (en derin −0.08 m, 2026-12-18). Yaya rotası kaydırılabilir (Görev 1) ya da kurtarma hareketleri yayaya karşı ayarlanabilir (Görev 3). 🔧 2026-12-18: kurtarma sırası önce 5 s bekle, sonra geri, en son dön (`behavior_trees/`, K16). Sim: 2/2 vardı, kilit yok, ama yayalar robota yürüyünce 1–2 temas kalıyor. 🔧 2026-12-20 (Görev 1): kilidin sebebi yaya kodundaydı, robota değen yaya geri çekilemiyordu; düzeltildi, `ped_6` duraktan uzaklaştırıldı | orta | Görev 3 (+ Görev 1: yaya rotası) |
| 18 | Dar kapılarda agile yarı yarıya takılıyor: kayıtlı haritada (AMCL) 0.80 m kafe kapısını da 0.84 m koridor kapısını da 4 denemede 2'şer kez geçti (2026-12-18). Takılınca kapının ağzında RPP "collision ahead"; AMCL'in yan hatası (0.15–0.2 m) kapıdaki payla (0.155–0.175 m) aynı büyüklükte. Kapıyı daha açmak heavy'yi de içeri alır ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.7). 🔧 2026-12-18 (Görev 3 tarafı, K15): her kapı geçişi kapı ekseninde iki pozla düz, iki kapıda %35 yavaş bölge, agile payı 1 cm, kapı yakınında global costmap temizliği. Sim (3. tur): kafe giriş 4/4, çıkış 4/4, koridor 4/4 (önce 2/4). Görev 2 tarafı: PR #20 (`max_beams` 360) ile kapı çevresinde AMCL yan hatası ort. 0.05 m (önce 0.15–0.2). 🔧 2026-12-20 (Görev 1): koridor kapısı 1.80 m'ye açıldı, iki robot da geçiyor; dar kapı olarak yalnız kafe kapısı kaldı | orta | Görev 2 (konum doğruluğu) + Görev 3 (kapıya düz yaklaşma, yavaşlama) |

## Sıradaki adımlar

1. ✅ GitHub reposu açıldı (özel): https://github.com/sevdesosyalaykalayci-maker/campus-delivery-ros2 — ekip arkadaşlarını Settings → Collaborators'tan repo sahibi ekler.
2. KT0 (H1): herkes klonlar, derler, `bringup.launch.py` açar.
3. Görev 2: ✅ gerçek poz + lokalizasyon hatası ölçümü (`gorev2-slam/lokalizasyon-hatasi`), ✅ otomatik haritalama turu, harita kaydı (KT1), IoU, parametre deneyleri (`gorev2-slam/haritalama`). ✅ kayıtlı haritada lokalizasyon (`localization.launch.py`, H3) ve `make_tour` (`gorev2-slam/lokalizasyon`). ✅ H5 m-explore karşılaştırması (`gorev2-slam/map-merge-karsilastirma`). ✅ H6 (bilinmeyen poz, gecikme). Sıradaki: yeni dünyada heavy ile teslimat haritası.
4. ✅ Görev 3: 7 maddenin hepsi `gorev3-nav/robot-awareness` dalında (PR bekliyor). Sıradaki Görev 3 işi: kayıtlı haritada tekrar ölçüm, RPP / MPPI karşılaştırması (H5).
5. Görev 4: Nav2 `ComputePathToPose` ile robot başına mesafe matrisi.

### 2026-12-08 — Görev 4: hareketli depo ile teslimat turları (dal `gorev4-gorev-atama/hareketli-depo`)
- **Problem:** X sabit teslimat noktası, taşıyıcı (agile) bir seferde en fazla Y koli taşır. Depo sabit değil:
  heavy robot bir zaman çizelgesine göre durak durak gezer (`depot_schedule`: konum + varış/ayrılış zamanı).
  Agile yeniden yüklemeyi deponun o an park ettiği yerde yapar; erken gelirse bekler, depo ayrılmadan yüklemeyi bitirmelidir.
  Bu, hareketli/zamana bağlı depolu kapasiteli araç rotalama (CVRP) problemi.
- **Çözüm (`campus_delivery_tasks/mobile_depot.py`, ROS'suz):** turlar ≤ Y koli; sabit bir tur dizisi için tam DP
  (tur, depo durağı, son nokta) → en erken bitiş; tur içi sıra Held-Karp ile tam (≤ 9 nokta, üstü NN + 2-opt);
  üstte yerel arama (nokta taşı, iki nokta değiştir, iki turun sırasını değiştir). Amaç: son teslimatın zamanı, eşitlikte mesafe.
  17 birim testi (kaba kuvvetle karşılaştırma dahil).
- **Düğümler:** `mobile_depot_manager` (heavy'yi çizelgeye göre `navigate_to_pose` ile sürer ve durağın 2.5 m soluna park ettirir;
  agile durağın 2.5 m sağındaki yükleme pozunda bekler, teslimatları `plan_executor` üzerinden yapar; durak pozu teslimata boş kalır.
  Agile yüklerken depo kalkmaz; yükleme süresi kalmadıysa kalan teslimatlar yeniden planlanır),
  `plan_depot` (ROS'suz plan çıktısı), `distance_matrix` (Nav2 `compute_path_to_pose` ile yol uzunluğu matrisi).
- **Varsayımlar:** zamanlar görev başlangıcından saniye (sim zamanı); buluşma yalnızca deponun park ettiği duraklarda;
  depo durakları `campus_layout.yaml` konumları ve `narrow_only` olamaz; her nokta varsayılan 1 koli.
- **Sim denemeleri (2026-12-10, headless):** 1. koşu: ilk planlar plan_executor bağlanmadan kayboldu; 2. koşu: agile depo
  durağında bekleyip heavy'yi tıkadı; 3. koşu: 7 teslimattan 6'sı 14 dk içinde, D5 depo park halindeyken aynı noktaya gitmeye
  çalışıp sıkıştı, depo yükleme sürerken kalktı. Hepsi düzeltildi; turlar plandan ~%30–40 uzun sürdüğü için `speed_mps` 0.6'ya indi.
- **v1** (sabit teslimat listesi, simde 7/7) dalı: `gorev4-gorev-atama/hareketli-depo-v1`.
- **Dinamik mod** (`config/mobile_depot_dynamic.yaml`, `dynamic.enabled: true`): başta 5 rastgele koli, her 20 s'de bir yeni koli
  (rastgele teslimat noktası, `seed` ile tekrarlanabilir, en fazla `max_parcels`). Agile her yeni sefere çıkarken ve her yeniden
  yüklemede bekleyen tüm kolilerin rotasını baştan hesaplar (`replan_from`), ilk turu alır. Koli yoksa `idle` bekler.
  `ros2 launch campus_delivery_tasks mobile_depot.launch.py mission_file:=$(ros2 pkg prefix campus_delivery_tasks)/share/campus_delivery_tasks/config/mobile_depot_dynamic.yaml`
- **Tasarım belgesi:** neyi neden yaptığımız, kararlar ve alternatifler → [GOREV4_TASARIM.md](GOREV4_TASARIM.md).

### 2026-12-10/11 — Görev 4: son durak düzeltmesi, dinamik mod denemeleri (dal `gorev4-gorev-atama/hareketli-depo`, PR #6)
- **Hata (bulundu ve düzeltildi, `3fa8d36`):** yükleme anındaki yeniden planda (`replan_from(..., loading_at=w)`)
  bulunulan durak yalnızca `[şimdi, şimdi + load_time_s]` olarak listeye giriyor, durağın kalan penceresi atılıyordu.
  Son durakta (`depart` yok = ∞) kapasiteden fazla koli bekliyorsa ikinci tur için durak kalmıyor, hepsi `rejected`
  oluyor ve manager aynı noktada sürekli "yükle → planla" döngüsüne giriyordu (40 kolilik stres testinde 18. kolide kilit).
  Diğer duraklarda da agile aynı durağa ikinci kez dönüp yükleyemiyordu.
  Çözüm: durağın kalan kısmı `[şimdi + load_time_s, depart]` (en az bir yükleme sığıyorsa) sonraki turlar için listede kalıyor.
  Yeni test: `test_reload_at_last_stop_keeps_the_stop`. `test_mobile_depot.py` 23/23 geçiyor.
- **Çevrimdışı dinamik mod denemeleri** (manager'ın dinamik mantığının ROS'suz birebir kopyası; Öklid mesafe, 0.6 m/s,
  depo çizelgeye tam uyuyor varsayımı):
  | Senaryo | Düzeltmeden önce | Düzeltmeden sonra |
  |---------|------------------|-------------------|
  | 15 koli, seed 1–10 | 15/15, ort. 14,7 dk (13,2–18,2) | 15/15, ort. 12,3 dk (10,0–13,5) |
  | 20 koli, seed 11–15 | — | 5/5 başarılı, 20/20, 13,8–15,3 dk |
  | 40 koli, seed 7 / 4 | 18/40'ta kilit | 40/40, 25,7 / 29,0 dk |
  Düzeltme 15 kolide ortalama 2,4 dk kazandırıyor: agile artık yakındaki birkaç koliyi bırakıp aynı durağa dönebiliyor.
  Koli başına bekleme (geliş → teslim) ortalama ~5,5 dk, en kötü ~13 dk.
- **Gazebo denemesi (2026-12-11, GUI + RViz, NVIDIA):** `3fa8d36` derlendi, iki Nav2 ilk denemede aktif; dinamik görev
  başladı, ilk tur (P2, P5) teslim edildi, ~1,5 dk sonra elle durduruldu (tam koşu yapılmadı). Kapanışta agile
  `collision_monitor` segfault (exit -11) verdi, yalnızca kapanırken; çalışmayı etkilemedi.
- **Sıradaki:** dinamik modun Gazebo'da baştan sona koşusu (15 koli) ve plan/gerçek süre karşılaştırması;
  `distance_matrix` ile Nav2 yol uzunluklarını kullanıp `speed_mps` kalibrasyonu.

### 2026-12-18 — Görev 4: rastgele teslimat noktaları, yolda ekstra yükleme, anlık Nav2 yol maliyeti (dal `gorev4-gorev-atama/yolda-yukleme`)
- **İstenen:** teslimat hedefleri `campus_layout.yaml`'daki isimli noktalardan rastgele; agile kapasitesi 3; rotalar o anki
  en kısa yol maliyetiyle; teslimat sırasında, kalan kolilere giderken depoya uğrayıp ekstra koli almak toplam süreyi
  kısaltıyorsa bunu yapmak. Amaç: tüm kolileri en kısa toplam sürede (en az bekleme ile) teslim etmek.
- **Varsayımlar:** heavy hâlâ çizelgeye göre gezen hareketli depo, agile tek taşıyıcı (Görev 4 v1/dinamik mod ile aynı).
  Rastgele hedef havuzu 8 isimli noktadan `distribution_center` hariç 7 nokta (koliler oradan çıkıyor; `bays` olan konum
  yükleme merkezi sayılıyor). `garden_cafe` (`narrow_only`) hedef olabilir, çünkü taşıyıcı agile; depo durağı olamaz.
- **Rastgele hedefler:** dinamik modun varsayılan havuzu artık bu 7 nokta (`delivery_candidates`); sabit görevde
  `random_deliveries: {count, seed}` ile ek rastgele koliler (`R1, R2, ...`).
- **Yolda ekstra yükleme (`check_top_up`):** agile her teslimattan sonra, araçta hâlâ koli varsa ve depoda koli bekliyorsa
  iki seçeneği baştan planlayıp karşılaştırıyor: (a) *devam*: araçtakileri en iyi sırayla bırak, sonra her zamanki gibi
  depoya dön; (b) *uğra*: şimdi depoya git, kapasiteyi doldur (araçtakiler + ekstra ≤ 3), hepsini birlikte dağıt.
  (b) tüm bilinen kolileri en az `top_up.min_gain_s` (5 s) erken bitiriyorsa (ya da daha çok koli kurtarıyorsa) agile
  depoya döner. Planlayıcıda araçtaki koliler ilk tura "sabitlenebiliyor" (`plan(..., pinned=...)`), yükleme anındaki
  yeniden plan da bunu kullanıyor.
- **Anlık yol maliyeti (`path_costs.py`, `live_path_costs:=true` varsayılan):** görev başlamadan 8 nokta arasındaki 28 çiftin
  Nav2 yol uzunluğu agile'ın planlayıcısından (`compute_path_to_pose`) alınıyor (simde 16 s), görev boyunca agile dururken
  (bekleme, yükleme, karar) yenileniyor; her ekstra yükleme kararından önce bulunulan yerden tüm hedeflere ve depo
  duraklarına olan yollar yeniden hesaplanıyor. Robot sürerken istek gönderilmiyor: aynı planner_server navigasyonun
  yeniden planlamasını da yapıyor, araya girmek onu keserdi. Başarısız istek bilinen değeri silmiyor (planlayıcı zaman aşımı
  bir yeri "ulaşılamaz" yapmasın).
- **Manager:** turun teslimatları artık `plan_executor`'a tek tek gönderiliyor (her teslimattan sonra karar noktası);
  depo kaçırılırsa araçtakiler önce teslim ediliyor, kalan koliler sonra yeniden planlanıyor. `/fleet/depot_mission`
  JSON'una `on_board` ve `top_ups` eklendi.
- **Çevrimdışı karşılaştırma** (`simulate`, manager'ın karar mantığı, depo çizelgeye tam uyuyor, Öklid, 0,6 m/s; 15 koli,
  başta 5, her 20 s'de bir, hedefler 7 noktadan): ekstra yüklemeyle ortalama **21,5 → 20,6 dk**, 10 seed'in hiçbirinde
  daha kötü değil, en iyi durumda (seed 4) **25,1 → 20,3 dk** (3 ekstra yükleme). 10 kolinin hepsi baştan belliyken
  (statik) 16,1 → 15,7 dk. Eski 12,3 dk'lık ortalama `distribution_center`'a da koli üretiyordu (o koliler bedava), bu
  yüzden yeni sayılar daha yüksek. `mobile_depot_dynamic.yaml`'da `seed` 7 → 4 (ekstra yüklemeyi gösteren senaryo).
- **Testler:** `test_mobile_depot.py` 28 test (6 yeni: sabitlenmiş koliler, yolda uğramanın kârlı/kârsız olduğu durumlar,
  eşik, rastgele hedef havuzu, çevrimdışı simülasyonda kazanç). `ament_flake8` temiz (eski E302 düzeltildi).
- **Gazebo denemeleri (2026-12-18, GUI + RViz, `localization:=true`, NVIDIA, 15 koli seed 4):**
  - 28 nokta çiftinin Nav2 yol uzunluğu 16 s'de hesaplandı, 0 hata.
  - 1. koşu (yayasız): agile ilk seferde Albert Long Hall'a 3 koli götürdü, 2'sini teslim etti. Her teslimattan sonra
    ekstra yükleme kontrolü çalıştı, iki kontrolde de uğramak daha geç bitiriyordu (1913 s'ye karşı 2052 / 2313 s),
    uğramadı. Sonra iki robot da konumunu kaybetti (gerçek konuma göre AMCL hatası heavy 31 m, agile 20 m ve 161°):
    "Failed to make progress", "Resulting plan has 0 poses", kurtarma dönüşleri. Aynı yere giden koliler ayrı hedef
    olarak gönderiliyordu; artık tek plan (robotun durduğu yere verilen hedef boş yol üretebiliyor).
  - 2. ve 3. açılış: iki Nav2'de de `controller_server` aktif olmadı. Sebep: önceki koşudan kalan iki Nav2 süreci
    (aynı isimli düğümler). Hepsi öldürülüp `/dev/shm/fastrtps_*` silinince açıldı.
  - 4. koşu (12 yaya, `ground_truth.launch.py` açık): agile dağıtım merkezinde yükleyip yola çıktı, t = 242 s'de
    (gerçek konum −46,8, 72,8; Kız Yurdu kuzeydoğusu) AMCL tahmini **tek adımda 36 m** (−74,0, 96,7) noktasına sıçradı.
    Hemen öncesinde hata 0,45–0,67 m. Bu sırada `initialpose` gelmedi, AMCL'de `recovery_alpha` kapalı. Bilinen sorun
    #16 ile aynı belirti; teslimat kodu AMCL'e dokunmuyor. Konum kaybı bekçisi (hata > 3 m) koşuyu durdurdu. CSV'ler:
    `~/campus_delivery_logs/topup_run3/loc_error_*.csv`.
  - Sonuç: ekstra yükleme kararı simde doğru çalışıyor, ama kayıtlı haritada AMCL konumu kaybettiği için tam koşu
    yapılamadı. Önce Görev 2'nin AMCL düzeltmesi (`max_beams`, GNSS füzyonu) ya da test için gerçek konumla lokalizasyon.

### 2026-12-19 — Görev 1'den Görev 3'e: agile kafeden her zaman düz çıkıyor (dal `gorev3-nav/kafeden-duz-cikis`)
- **Sorun:** PR #18 ile #19 birlikte çalışınca çıktı. `plan_executor` kafeden düz çıkışı yalnız kafe planın son durağı
  değilse ekliyordu; depo modu her yere ayrı plan gönderdiği için kafe hep son duraktı. Robot kafedeyken gelen yeni plan
  (normal modda yeni istek) da çıkış pozu almıyordu.
- **Değişen:** `plan_executor.add_gate_crossings`: `narrow_only` durağın ardından her zaman çıkış pozları; plan kapının
  arkasında başlıyorsa önce çıkış. Yalnız çıkış başarısızsa plan `succeeded` (teslim yapıldı). 1 yeni birim testi.
- **Simülasyon** (başsız, kayıtlı harita + AMCL 360 ışın, yaya yok, RTF ~0.55–0.75):

  | Kafeden çıkış | Sonuç | Kapıda eksenden sapma | "collision ahead" |
  |---|---|---|---|
  | Eski: doğrudan `navigate_to_pose` (depo modunun yaptığı) | **0/4**, 200 s'de çıkamadı, 3'ü kapının ~0.2 m içinde takılı | — | 0 / 114 / 794 / 212 |
  | Yeni: robot kafedeyken başka yere plan | **4/4**, 92–104 s | ≤ 0.02 m | 0 |
  | Yeni: son durağı kafe olan plan (giriş + çıkış) | **3/3**, 175–208 s | ≤ 0.02 m | 0 |

  4. giriş + çıkış denemesinde plan `succeeded` bitti, ama test betiği son konumu okuyamadı; tabloya sayılmadı.
- **Bilinmesi gereken:** kapıdan geçiş yavaş (3 m için simde ~1 dk; muhtemelen %35 yavaş bölge + yakın engel yavaşlaması). Son durak
  kafe ise plan teslimden ~90 s sonra `succeeded` olur; depo modunun teslim saati de o kadar geç yazılır.
- Tam depo modu koşusu (`mobile_depot_manager` ile) bu değişiklikle henüz denenmedi.
