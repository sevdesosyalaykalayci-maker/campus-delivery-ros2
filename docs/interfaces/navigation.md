# Görev 3 arayüz sözleşmesi: Navigasyon (Nav2 + engelden kaçınma)

Sahibi: Görev 3 (`campus_delivery_navigation`). Genel sözleşme: [INTERFACES.md](../INTERFACES.md).
Bu dosya, navigasyonun **diğer görevlerden ne beklediğini** ve **onlara ne verdiğini** söyler.
Buradaki bir isim, tip veya format değişecekse önce bu dosyada PR açılır ve ilgili görev etiketlenir.

## 1. Görev 3'ün beklediği girdiler

| Girdi | Tip / format | Kimden | Kural |
|-------|--------------|--------|-------|
| `/clock` | rosgraph_msgs/Clock | Görev 1 (köprü) | tüm düğümler `use_sim_time: true` |
| `/tf`, `/tf_static` | tek global ağaç | Görev 1/2 | `map → <ns>/map → <ns>/odom → <ns>/base_footprint` her an çözülebilmeli |
| `<ns>/odom → <ns>/base_footprint` | TF, ≥ 20 Hz | Görev 2 (EKF) | **tek** yayıncı; local costmap'in `global_frame`'i |
| `map → <ns>/base_footprint` | TF zinciri | Görev 2 | global costmap, `robot_obstacle_scan`, `traffic_manager` bunu kullanır. İki mod: **SLAM** (varsayılan) `map → <ns>/map` (statik, spawn) `→ <ns>/odom` (slam_toolbox); **kayıtlı harita** (`localization:=true`) `map → <ns>/odom` doğrudan AMCL'den (`map → <ns>/map` statik TF'i yine yayınlanır, `robot_scan_filter` için). Navigasyon iki modda da aynı çalışır, sadece `map → … → base_footprint` zincirine bakar |
| `/map` | nav_msgs/OccupancyGrid | Görev 2 (`map_merger` ya da `map_server`) | çerçeve `map`, 0.05 m, **transient local**, değerler −1/0/100. Diğer robotlar haritada **olmamalı** (`robot_scan_filter`). Kayıtlı harita modunda varsayılan harita (`maps/campus.yaml`, Deney A) doğu yarısında ~1 m doğuya kaymış: dar bahçe kapısı ve doğu binaları için global plan bu kadar yanlış olabilir, local costmap LiDAR'la düzeltir |
| `/<ns>/scan` | sensor_msgs/LaserScan | Görev 1 | çerçeve `<ns>/lidar_link`, sensor-data QoS, ham (filtrelenmemiş) tarama: costmap'ler yayaları ve diğer robotu buradan görür |
| `/<ns>/odometry/filtered` | nav_msgs/Odometry | Görev 2 | Nav2 `odom_topic` |
| `/<ns>/cmd_vel` (abone) | geometry_msgs/**Twist** | Görev 1 (köprü) | Stamped değil |
| `campus_layout.yaml` → `locations` | `{ad: {pose: [x, y, yaw]}}` | Görev 1 | `map` çerçevesinde, metre/radyan; durak adları buradan çözülür |
| `robots.yaml` | bkz. §4 | Görev 3 | robot boyutu/hızı için **tek doğruluk kaynağı** |

Eksik girdi durumunda davranış:
- `map → <ns>/base_footprint` yoksa o robot, diğerlerinin `robots_layer`'ına çizilmez ve trafik kuralına girmez.
- `/map` henüz gelmediyse global costmap bekler (`allow_unknown: true`, bilinmeyen alana plan yapılabilir).

## 2. Görev 3'ün verdiği çıktılar

### Aksiyonlar (robot başına, `/<ns>/…`)

| Aksiyon | Tip | Kim kullanır | Not |
|---------|-----|--------------|-----|
| `navigate_to_pose` | nav2_msgs/action/NavigateToPose | Görev 4 yürütücüsü, RViz | tek hedef |
| `navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | Görev 4 | durakta bekleme yok |
| `follow_waypoints` | nav2_msgs/action/FollowWaypoints | plan_executor (çok duraklı rota) | her durakta 2 s bekler, `stop_on_failure: true`: ilk başarısız durakta durur, `missed_waypoints[0]` o durak; plan_executor 3 s sonra 3 kez yeniden dener, sonra atlar |
| `compute_path_to_pose` | nav2_msgs/action/ComputePathToPose | Görev 4 (mesafe matrisi) | `planner_id: "GridBased"`, `use_start: false` ise robotun konumundan; plan yoksa hata kodu → `math.inf` |

Hedef pozları **her zaman** `header.frame_id: "map"` ile gönderilir.

### Topicler

| Topic | Tip | Not |
|-------|-----|-----|
| `/<ns>/plan` | nav_msgs/Path (`map`) | planner'ın ürettiği **her** yol (Görev 4'ün mesafe sorguları dahil) |
| `/<ns>/received_global_plan` | nav_msgs/Path (`<ns>/base_footprint`) | controller'ın (RPP) **şu an takip ettiği** yolun local costmap içindeki kısmı, robot çerçevesinde; "robot gidiyor" bilgisi bundan alınır |
| `/<ns>/robots_scan` | sensor_msgs/LaserScan (`<ns>/base_footprint`, 720 ışın, 8 m) | diğer robotların gövdesi, TF'ten üretilen sanal tarama; sadece costmap `robots_layer` içindir |
| `/<ns>/yielding` | std_msgs/Bool | `true` = robot diğerine yol veriyor (bekliyor). Değişince + 2 Hz. Görev 4 durumu `RobotStatus.BLOCKED` yapabilir, metrik olarak "bekleme süresi" sayılabilir |
| `/<ns>/local_costmap/costmap`, `/<ns>/global_costmap/costmap` | nav_msgs/OccupancyGrid | RViz |

| `/fleet/closed_paths` | std_msgs/String (transient local) | şu an kapalı yol id'leri, `"square_center,garden_gate"` |
| `/keepout_filter_mask`, `/costmap_filter_info` | OccupancyGrid / CostmapFilterInfo | closure_manager → global costmap KeepoutFilter |
| `/speed_filter_mask`, `/speed_filter_info` | OccupancyGrid / CostmapFilterInfo | speed_zone_manager → global costmap SpeedFilter (hücre = max hızın %'si, 0 = sınır yok) |
| `/<ns>/speed_limit` | nav2_msgs/SpeedLimit | SpeedFilter → controller_server; robot yavaş bölgedeyken yüzde |
| `/fleet/active_speed_zones` | std_msgs/String (transient local) | şu an etkin yavaş bölgeler |
| `/fleet/robot_status` | campus_delivery_interfaces/RobotStatus | plan_executor, 2 Hz/robot (yük alanları 0: ağırlık plan mesajında yok) |
| `/<ns>/plan_execution` | std_msgs/String (JSON) | plan_executor: `{"plan","state","current_stop","stops","missed_stops","elapsed_s"}` |
| `/fleet/nav_metrics` | std_msgs/String (JSON) | nav_metrics: hedef başına bir satır (§10) |
| `/pedestrians/poses` | geometry_msgs/PoseArray (`map`) | pedestrian_sim (test aracı); Görev 1'in yayaları gelince onlar da bunu yayınlamalı |

### Girdi topic'leri (diğerleri yayınlar, Görev 3 dinler)

| Topic | Tip | Kim | Format |
|-------|-----|-----|--------|
| `/fleet/plans` | DeliveryPlan | Görev 4 fleet_manager | §3 |
| `/fleet/speed_zones` | std_msgs/String | senaryo scripti, elle | `"enable:<id>"`, `"disable:<id>"`; id'ler `config/speed_zones.yaml` |
| `/fleet/blocked_paths` | std_msgs/String | Görev 1 senaryo scripti, elle | `"close:<id>"`, `"open:<id>"`, sadece `"<id>"` = kapat; id'ler `config/closures.yaml` |

### Hız zinciri

```
controller_server / behavior_server → /<ns>/cmd_vel_nav
    → traffic_manager (yol verirken sıfır) → /<ns>/cmd_vel_gated
    → velocity_smoother → /<ns>/cmd_vel_smoothed
    → collision_monitor (temasa collision_time kala yavaşlar/durur) → /<ns>/cmd_vel → Gazebo
```
`traffic:=false` → smoother doğrudan `cmd_vel_nav` dinler; `collision_monitor:=false` → smoother doğrudan `cmd_vel`'e yazar.

## 3. Çok duraklı rota: Görev 4 → Görev 3

Görev 4 bir robota `campus_delivery_interfaces/DeliveryPlan` (`robot_id`, sıralı `PlanStop[]`) üretir.
Yürütücü (Görev 4, H6) bunu şöyle Nav2'ye çevirir:

1. Her `PlanStop.location` adı `campus_layout.yaml` `locations[ad].pose` ile `[x, y, yaw]`'a çevrilir.
2. Ardışık **aynı konumdaki** duraklar tek waypoint olur (ör. aynı yerde iki pickup).
2b. Dar kapı geçişleri düz sürülür (2026-12-18, bilinen sorun 18): her geçiş için kapı ekseninde, kapının 1.5 m
   önünde ve 1.5 m arkasında, ikisi de geçiş yönüne bakan **iki kapı pozu** eklenir. Kapının arkasındaki durağa
   (`narrow_only`, ör. `garden_cafe`) girerken ve çıkarken (2026-12-19'dan beri son durakta da; plan robot kapının
   arkasındayken gelirse önce çıkış sürülür); ayrıca düz çizgisi bir kapının
   çitini kesen her bacakta, robot kapıya sığıyorsa. Kapılar `campus_layout.yaml` `walls`'tan bulunur (`gates.py`). Bu pozlar durak değildir:
   `current_stop` sıradaki gerçek durağı gösterir, `missed_stops`'a girmez, 1 yeniden denemeden sonra atlanır.
   Son durak kapının arkasındaysa plan, robot dışarı çıkınca biter (`succeeded` simde teslimden ~90 s sonra gelir);
   yalnız çıkış başarısız olursa plan yine `succeeded` olur.
   Kapatmak için `plan_executor` parametresi `gate_approach:=false`.
3. `/<robot_id>/follow_waypoints` aksiyonuna `poses: PoseStamped[]` (`frame_id: map`) gönderilir.
4. Feedback `current_waypoint` = şu anki durak indeksi; sonuçta `missed_waypoints` (Jazzy: `WaypointStatus[]`, hata kodu ile) atlanan duraklardır → Görev 4 yeniden atar.
5. Durakta yükleme/boşaltma süresi şimdilik `waypoint_pause_duration: 2000` ms (Nav2 parametresi); farklı süre gerekiyorsa yürütücü waypoint başına ayrı `navigate_to_pose` kullanır.

Bunu `plan_executor` (Görev 3) yapar: `/fleet/plans`'ı dinler, robot başına yeni plan eskisini iptal eder,
boş plan sadece iptal eder. İlerleme `/<ns>/plan_execution` ve `/fleet/robot_status`'ta.

**Görev 4'ün hareketli depo modu `plan_executor`'a dayanır** (`executor:=false` ile ÇALIŞMAZ): taşıyıcının (agile)
teslimat turları `/fleet/plans` → `plan_executor` ile yürür, depo (heavy) ise `mobile_depot_manager`'dan doğrudan
`/heavy/navigate_to_pose` ile sürülür. Bu yüzden aşağıdaki iki çıktı **sabit sözleşmedir**; değişecekse önce bu dosyada
PR açılır ve Görev 4 etiketlenir.

`/<ns>/plan_execution` (std_msgs/String, JSON, her değişiklikte):

| Alan | Tip | Anlamı |
|------|-----|--------|
| `plan` | int | yürütücünün plan sayacı (1, 2, …) |
| `state` | `"running"` \| `"succeeded"` \| `"failed"` \| `"canceled"` | `failed` = en az bir durak atlandı ya da aksiyon reddedildi |
| `current_stop` | int \| null | şu anki durağın plan içindeki indeksi; `running` değilse `null` |
| `stops` | string[] | planın durakları **aynen** `"P:<request_id>@<location>"` / `"D:<request_id>@<location>"` (PICKUP = P, diğer her eylem D) |
| `missed_stops` | int[] | 3 denemeden sonra atlanan durakların indeksleri |
| `elapsed_s` | float | plan başlangıcından beri sim saniyesi |

`/fleet/robot_status` (RobotStatus, robot başına 2 Hz): `pose` (TF'ten, `map`), `state` = `NAVIGATING` (bir plan
yürüyor **ya da** robotun `navigate_to_pose` aksiyonunda çalışan bir hedef var, ör. depo hedefi veya RViz),
`BLOCKED` (aynısı + yol veriyor), aksi hâlde `IDLE`; `current_target_location` ve `onboard_request_ids` sadece plan
yürürken dolu. Yük alanları 0 (ağırlık plan mesajında yok).

## 4. `robots.yaml` (Görev 3, tek doğruluk kaynağı)

`src/campus_delivery_navigation/config/robots.yaml`, robot başına:

| Anahtar | Örnek (heavy / agile) | Kullanan |
|---------|-----------------------|----------|
| `robot_radius` | 0.67 / 0.31 (footprint'in çevrel yarıçapı) | `traffic_manager`, footprint boşsa costmap |
| `footprint` | dikdörtgen poligon, gövde + 3 cm (heavy 1.06×0.81, agile 0.48×0.38) | costmap'ler, collision_monitor |
| `body` | `[1.00, 0.75]` / `[0.42, 0.32]` | `robot_obstacle_scan` (diğer robotlara çizilen kutu, pay hariç) |
| `priority` | 1 / 2 | `traffic_manager`: çakışmada **küçük sayı bekler** (heavy, agile'a yol verir) |
| `inflation_radius`, `cost_scaling_factor` | 1.10 / 0.70 | costmap |
| `max_vel_x`, `max_vel_theta`, `max_accel_x`, `max_accel_theta`, `lookahead_dist` | | RPP, velocity_smoother |
| `local_costmap_size`, `obstacle_max_range` | | local costmap |
| `collision_time` | 1.0 / 0.6 s | collision_monitor: temastan bu kadar önce durur |
| `slowdown_radius` | 1.3 / 0.7 m | collision_monitor: bu yarıçapta bir şey varsa yarı hız |

Robot boyutu değişirse (Görev 1, URDF) `body`, `robot_radius` ve `footprint` birlikte güncellenir;
`campus_delivery_slam/launch/slam.launch.py` içindeki `FOOTPRINT` de aynı ölçüye bakar (Görev 2).

## 5. Robotların birbirini görmesi (madde 1)

heavy'nin LiDAR'ı 0.51 m'de (Panther), agile'ın (Jackal) gövdesi ondan alçak ve kargo sepeti LiDAR'a görünmez:
heavy agile'ı **göremez**. (Kutu robotlarda 0.68 m / ~0.23 m idi.)
Çözüm: `robot_obstacle_scan` her robot için diğerlerinin TF pozundan sanal bir tarama (`/<ns>/robots_scan`)
üretir; iki costmap'te ayrı bir `ObstacleLayer` (`robots_layer`) bunu işler. Katmanın kendi ızgarası
olduğu için her güncellemede tüm daireyi temizler (eski robot konumu kalmaz) ama LiDAR katmanındaki
gerçek engelleri silmez. `robot_awareness:=false` ile kapatılır.

## 6. Yol verme kuralı (madde 2)

`traffic_manager` (filonun tamamı için tek düğüm), her robotun önümüzdeki 4 m'lik planını karşılaştırır:

1. İki robot 6 m'den yakın ve planları `r1 + r2 + 0.3 m`'den yakın geçiyorsa çakışma var.
2. Robotlardan biri **zaten** diğerinin yolundaysa o önce geçer (yolu boşaltır), diğeri bekler.
3. Değilse `priority` küçük olan bekler (heavy, agile'a yol verir; 2026-12-11'e kadar tersiydi).
4. Çakışma 1 s boyunca kalkınca bekleyen robot devam eder.
5. Kilitlenme kırıcı: 20 s bekleyen robot için roller 10 s boyunca değişir.
6. Hedefi bitmiş (park etmiş) robot kimseyi bekletmez; diğer robot onun etrafından plan yapar.
7. **Aynı hedef:** iki robotun hedefi 1.5 m'den yakınsa (aynı durak) hedefe zaten 2 m yakın olan durağı tutar, değilse
   düşük öncelikli bekler ve **roller hiç değişmez** (kilitlenme kırıcı bu durumda çalışmaz). Hedef = `/<ns>/plan`'ın son
   noktası (robotun bulunduğu yerden başlayan planlar; Görev 4'ün mesafe sorguları sayılmaz). Bekleyen robot hedefe
   6 m'den uzaksa yürümeye devam eder.

**Yükleme noktaları (`config/bays.yaml`):** dağıtım merkezinde heavy (−61.0, 91.2), agile (−58.0, 91.5), yan yana, 3 m
arayla (gerçek ölçekli dünya; şematik dünyadaki (−11.0, −10.2) / (−8.0, −10.5) `legacy/schematic_world/`'da). `campus_layout.yaml`'da `bays` varsa o geçerli (Görev 1). Sadece `plan_executor`'dan geçen duraklar için.
Görev 4'ün depo modu kendi pozlarını doğrudan `navigate_to_pose` ile kullanır: depo (heavy) durağın 2.5 m soluna,
binadan ≥2.5 m (dağıtım merkezinde ≈(−12.5, −9.5)), taşıyıcı (agile) 2.5 m sağına (≈(−7.5, −10.5)). İki düzen aynı
fikirde (heavy solda, agile sağda); agile'ın `plan_executor` ile dağıtım merkezine dönüşü (−8.0, −10.5)'e gider, yükleme
pozuna 0.5 m, park etmiş depoya 4.6 m uzakta; çakışma yok.

Bekleme Nav2 hedefini iptal etmez; robot sadece durur. Bu yüzden `progress_checker.movement_time_allowance`
25 s'dir (> 20 s bekleme). Parametreler: `traffic_manager` ROS parametreleri (`trigger_distance`,
`lookahead`, `margin`, `plan_timeout`, `release_delay`, `max_wait`, `swap_time`).

## 7. Boyuta göre planlama (madde 3)

İki robotun da footprint'i dikdörtgen poligon (gövde + 3 cm). Planlayıcı (SmacPlanner2D) ve RPP bunu kullanır:
heavy'nin (Panther) iç yarıçapı 0.435 m, yani en az 0.87 m boşluk ister ve 0.80 m bahçe kapısından **hiç plan
üretmez** (`ComputePathToPose` hata 207). agile (Jackal, iç yarıçap 0.225 m: gövde + 1 cm, 2026-12-18) geçer. (2026-12-18'e kadar kutu
robotlar: 0.405 / 0.19 m, kapı 0.70 m.) Görev 4 bunu `narrow_only` yerine kullanabilir:
plan yok ⇒ `math.inf`. Inflation: heavy 1.10 m (geniş yollar tercih), agile 0.70 m (dar yollar ucuz).

## 8. Yürüyen öğrenciler (madde 4)

- Robotlar yayaları **sadece LiDAR ile** görür (local + global costmap obstacle_layer, 1 Hz yeniden planlama, RPP çarpışma kontrolü).
- `collision_monitor` (Nav2) son güvenlik katmanı: footprint'i mevcut hızla ileri simüle eder, temasa `collision_time` kala yavaşlatır/durdurur (LiDAR + `robots_scan`). `robots_scan` kaynağında `source_timeout: 0.0`: bu yardımcı kaynak takılırsa robot durdurulmaz (2026-12-18, bilinen sorun 13); kurtarma sırası önce bekle, sonra geri, en son dön (`behavior_trees/`, bilinen sorun 17).
- Test aracı: `ros2 launch campus_delivery_navigation pedestrians.launch.py` → `config/pedestrians.yaml`'daki 6 öğrenci
  (r 0.25 m, 1.7 m silindir, 0.7–1.2 m/s, gidip gelir). `attentive: false` olanlar (ped_2, ped_3, ped_6) robotu fark etmez,
  sadece gövdesine girmeden durur; kaçmak robotun işi. Gazebo servisleri `/world/south_campus/{create,set_pose}` köprülenir.
  Görev 1'in `<actor>` yayaları gelince bu araç kapatılır.

## 9. Kapanan yollar (madde 5)

`closure_manager`, `config/closures.yaml`'daki kapalı bölgeleri `/keepout_filter_mask` olarak yayınlar; her robotun global
costmap'indeki Nav2 `KeepoutFilter` bunları engel sayar ve robot bir sonraki yeniden planlamada (≤ 1 s) alternatif yola geçer.
Alternatif yoksa hedef kurtarma denemelerinden sonra başarısız olur (`plan_executor` → `missed_stops`).
Tanımlı id'ler: `square_center`, `garden_gate`, `east_walkway`, `albert_lawn` (hepsi başta açık).

**Fiziksel bariyer (`closure_mode`, varsayılan `both`):** bölge kapanınca Gazebo'ya turuncu inşaat çiti konur
(`/world/<world>/create`, açılınca `set_pose` ile yerin altına alınır). Çit yerleri `closures.yaml`'da `barriers:
[[x1, y1, x2, y2], ...]`, yoksa bölgenin dış çizgisi. Bir robot (TF) ya da yaya (`/pedestrians/poses`) çite
`barrier_clearance` (1 m) kadar yakınsa çit konmaz, saniyede bir yeniden denenir (kimse kutunun içinde kalmasın).

| `closure_mode` | Ne olur | Ne test eder |
|---|---|---|
| `keepout` | sadece maske (eski davranış) | filoya **bildirilen** kapanma |
| `physical` | sadece çit, maske yok | robotun çiti LiDAR ile **kendisinin fark etmesi** ve costmap'ten yeniden planlaması |
| `both` | çit + maske | gerçekçi: yol fiziksel olarak kapalı ve filo da biliyor |

Bilinen sınır: test yayaları (`pedestrian_sim`) çitleri bilmiyor, kapalı meydanın içinden geçebilirler.

**Yükleme noktaları:** `plan_executor` bir konumun `bays.<robot>` pozunu (varsa) `pose` yerine kullanır. Böylece aynı
noktaya giden iki robot birbirini beklemez. `campus_layout.yaml`'a `bays` eklemek Görev 1'in kararı; ekli değilse davranış aynı.

**Senaryo (`scenario_runner`):** `config/scenarios/demo.yaml` sim zamanında olayları sırayla gönderir (`submit` kargo
istekleri, `close` / `open` yol). `ros2 launch campus_delivery_navigation scenario.launch.py [scenario:=...] [pedestrians:=false]`,
bringup çalışırken. Her koşu aynı olayları aynı zamanda gönderdiği için metrikler karşılaştırılabilir.
`submit` olayı olmayan senaryo (ör. `config/scenarios/depot.yaml`, depo modu `fleet:=false` ile çalışır) fleet_manager'ı
beklemez, sim saati başlar başlamaz sayar.

## 9b. Yavaş bölgeler (speed filter)

`speed_zone_manager`, `config/speed_zones.yaml`'daki etkin bölgeleri `/speed_filter_mask` olarak yayınlar (hücre değeri =
`max_vel_x`'in yüzdesi). Global costmap'teki Nav2 `SpeedFilter` robot bölgedeyken `/<ns>/speed_limit` yayınlar, RPP hızını sınırlar.
Örtüşen bölgelerde düşük olan geçerli. Bölgeler: `campus_square` %60, `distribution_center` %40, `student_center_entrance` %50,
`dining_hall_entrance` %50, `library_entrance` %50 (başta kapalı), dar kapılar `garden_gate` ve `dorm_corridor_gate` %35
(2026-12-18; kapı çevresinde 5 × 3 m, agile 0.21 m/s). Çalışırken `/fleet/speed_zones` ile `enable:<id>` / `disable:<id>`.

Ek olarak `collision_monitor` içindeki `SlowNear` dairesi (heavy 1.3 m, agile 0.7 m; `robots.yaml` `slowdown_radius`) içinde
en az 4 nokta varsa (yaya, diğer robot, dar geçitte duvar) hız yarıya düşer.

## 10. Metrikler (madde 7)

`nav_metrics`, her `navigate_to_pose` hedefi için (follow_waypoints her durak için bir tane açar) bir CSV satırı yazar:
`~/.ros/campus_metrics/nav_metrics_<tarih>_<saat>.csv` (`metrics_dir:=`).

| Sütun | Anlamı |
|-------|--------|
| `duration_s`, `result`, `distance_m` | varış süresi, sonuç (succeeded/aborted/canceled), gidilen yol |
| `replans` | aynı hedefe yeni planın eskisinden > 0.5 m sapması (Nav2'nin her saniyeki aynı planı sayılmaz) |
| `recoveries` | Nav2 kurtarma davranışı sayısı |
| `yield_s` | diğer robota yol verirken beklenen süre |
| `min_clearance_m` | gerçek gövde ile en yakın şey (LiDAR noktaları, diğer robotun gövdesi, yayalar) arası en küçük boşluk |
| `collisions`, `near_misses` | boşluğun 0.03 m / 0.20 m altına inme sayısı (her yaklaşma bir kez) |

## 11. Launch

```bash
ros2 launch campus_delivery_navigation navigation.launch.py                         # heavy + agile, hepsi açık
ros2 launch campus_delivery_navigation navigation.launch.py robots:=agile
ros2 launch campus_delivery_navigation navigation.launch.py robot_awareness:=false traffic:=false \
    collision_monitor:=false keepout:=false speed_zones:=false executor:=false metrics:=false  # sade Nav2
ros2 launch campus_delivery_navigation pedestrians.launch.py                        # yürüyen öğrenciler
ros2 topic pub --once /fleet/blocked_paths std_msgs/msg/String "{data: 'close:square_center'}"
ros2 launch campus_delivery_navigation navigation.launch.py closure_mode:=physical   # robot çiti kendisi görsün
ros2 launch campus_delivery_navigation scenario.launch.py                           # demo senaryosu
```
