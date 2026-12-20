# Arayüz Sözleşmesi (INTERFACES)

Bu belge 4 kişinin paralel çalışabilmesi için **sabit** sözleşmedir. Buradaki bir isim/tip
değişecekse önce bu dosyada PR açılır, ekip onaylar, sonra kod değişir.
Genel plan: [ROADMAP.md](../ROADMAP.md) · Görev dağılımı: [TEAM_PLAN.md](TEAM_PLAN.md)
Görev ayrıntıları: [Navigasyon (Görev 3)](interfaces/navigation.md)

## 1. Robotlar ve namespace'ler

| Robot | Namespace | Boyut (U×G) | Çevrel yarıçap | Kapasite | Max hız | LiDAR menzili |
|-------|-----------|-------------|----------------|----------|---------|---------------|
| Heavy (4 teker, skid-steer) | `/heavy` | 1.00 × 0.75 m | 0.62 m | 50 kg | 0.8 m/s (Nav2: 0.7) | 20 m, 720 ışın, 10 Hz |
| Agile (diferansiyel) | `/agile` | 0.42 × 0.32 m | 0.25 m | 8 kg | 1.2 m/s (Nav2: 1.0) | 12 m, 360 ışın, 10 Hz |

Robot listesi her yerde `["heavy", "agile"]` sırasıyla kullanılır. Yeni robot = yeni namespace,
kod değişmez (sadece `campus_layout.yaml`, `robots.yaml`, `fleet.yaml`, `bridge_<ns>.yaml`).

## 2. TF ağacı (tek, ortak `/tf`)

Tüm robotlar **aynı** `/tf` ve `/tf_static` topiclerine yayın yapar; çerçeve adları `<ns>/` önekli.

```
map                                   (birleşik harita çerçevesi, /map)
├── heavy/map      [statik, slam.launch.py: spawn pozu]
│   └── heavy/odom          [slam_toolbox  → ileride AMCL / localization modu]
│       └── heavy/base_footprint   [EKF: robot_localization (tekerlek hızı + IMU gyro)]
│           └── heavy/base_link    [robot_state_publisher, frame_prefix="heavy/"]
│               ├── heavy/lidar_link, heavy/imu_link, heavy/lidar_mast, heavy/cargo_bed
│               └── heavy/{front,rear}_{left,right}_wheel
└── agile/map      [statik]
    └── agile/odom → agile/base_footprint → agile/base_link
                                             ├── agile/lidar_link, agile/imu_link, agile/caster
                                             └── agile/{left,right}_wheel
```

Kurallar
- `map → <ns>/map` = robotun `campus_layout.yaml` içindeki `robots.<ns>.spawn` pozu (bilinen başlangıç pozu varsayımı).
- `<ns>/odom → <ns>/base_footprint` **tek bir** kaynaktan yayınlanır: bringup'ta EKF (`odometry.launch.py`).
  `sim.launch.py` tek başına açılırsa (`odom_tf:=true`, varsayılan) Gazebo DiffDrive yayınlar
  (`bridge_<ns>_odom_tf.yaml`); bringup bunu `odom_tf:=false` ile kapatır.
- Sensör mesajlarının `header.frame_id` değerleri: `<ns>/lidar_link`, `<ns>/imu_link`; odometri `<ns>/odom` → `<ns>/base_footprint`.

## 3. Topicler

| Topic | Tip | Yayıncı | Abone | Not |
|-------|-----|---------|-------|-----|
| `/clock` | rosgraph_msgs/Clock | bridge | herkes | `use_sim_time: true` her düğümde |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | bridge, RSP, slam, statik | herkes | §2 |
| `/<ns>/scan` | sensor_msgs/LaserScan | bridge (gpu_lidar) | robot_scan_filter, costmap'ler | QoS: sensor data |
| `/<ns>/imu` | sensor_msgs/Imu | bridge | (EKF) | 100 Hz |
| `/<ns>/gps/fix` | sensor_msgs/NavSatFix | bridge (Gazebo navsat, Görev 1) | (Görev 2: navsat_transform) | çerçeve `<ns>/gps_link`, 10 Hz, yatayda 0.5 m gürültü; dünyanın orijini meydanın merkezi ([ROBOTLAR.md](ROBOTLAR.md) §3) |
| `/<ns>/odom` | nav_msgs/Odometry | bridge (DiffDrive) | EKF | ham tekerlek odometrisi, 30 Hz |
| `/<ns>/odometry/filtered` | nav_msgs/Odometry | EKF | Nav2 (`odom_topic`) | tekerlek hızı + IMU gyro |
| `/<ns>/scan_filtered` | sensor_msgs/LaserScan | robot_scan_filter | slam_toolbox | diğer robotlar silinmiş tarama |
| `/<ns>/joint_states` | sensor_msgs/JointState | bridge | RSP | tekerlek enkoderleri |
| `/<ns>/robot_description` | std_msgs/String | RSP | spawn, RViz | transient local |
| `/<ns>/cmd_vel` | geometry_msgs/Twist | collision_monitor (veya teleop) | bridge → Gazebo | **Twist** (Stamped değil) |
| `/<ns>/cmd_vel_nav` | geometry_msgs/Twist | controller_server, behavior_server | traffic_manager (`traffic:=false` → velocity_smoother) | (collision_monitor gelince araya girer) |
| `/<ns>/cmd_vel_gated` | geometry_msgs/Twist | traffic_manager | velocity_smoother | yol verirken sıfır ([navigation.md](interfaces/navigation.md)) |
| `/<ns>/robots_scan` | sensor_msgs/LaserScan | robot_obstacle_scan | costmap `robots_layer` | diğer robotların gövdesi (TF'ten sanal tarama) |
| `/<ns>/yielding` | std_msgs/Bool | traffic_manager | Görev 4 yürütücüsü, metrikler | `true` = diğer robota yol veriyor |
| `/<ns>/cmd_vel_smoothed` | geometry_msgs/Twist | velocity_smoother | collision_monitor | `collision_monitor:=false` → smoother doğrudan `cmd_vel` |
| `/<ns>/plan_execution` | std_msgs/String (JSON) | plan_executor (Görev 3) | Görev 4, metrikler | çok duraklı plan ilerlemesi |
| `/fleet/closed_paths` | std_msgs/String | closure_manager (Görev 3) | Görev 4 | kapalı yol id'leri, virgülle, transient local |
| `/fleet/speed_zones` | std_msgs/String | senaryo scripti, elle | speed_zone_manager (Görev 3) | `enable:<id>` / `disable:<id>` yavaş bölge |
| `/<ns>/speed_limit` | nav2_msgs/SpeedLimit | global costmap SpeedFilter | controller_server | yavaş bölgede max hız yüzdesi |
| `/fleet/nav_metrics` | std_msgs/String (JSON) | nav_metrics (Görev 3) | rapor | hedef başına satır, CSV ile aynı |
| `/pedestrians/poses` | geometry_msgs/PoseArray | Görev 1 yürüyen insanlar (`pedestrian_walker`) / pedestrian_sim (`actors:=false`) | nav_metrics, closure_manager, campus_markers | yaya konumları, `map` |
| `/campus/markers` | visualization_msgs/MarkerArray | campus_markers (Görev 1, `sim.launch.py`) | RViz | duraklar ve bina adları, yükleme noktaları, dar geçitler, kapanabilir bölgeler; `map`, transient local, bir kez |
| `/campus/live_markers` | visualization_msgs/MarkerArray | campus_markers | RViz | robot etiketleri (model, durum, taşınan koli, sıradaki durak; `/fleet/robot_status` ve `/<ns>/plan_execution`'dan) ve yayalar; 4 Hz |
| `/campus/plan_markers` | visualization_msgs/MarkerArray | campus_markers | RViz | her robotun son planı (`/fleet/plans`) numaralı rota olarak; transient local |
| `/<ns>/map` | nav_msgs/OccupancyGrid | slam_toolbox | map_merger | çerçeve `<ns>/map`, transient local |
| `/map` | nav_msgs/OccupancyGrid | map_merger | Nav2 global costmap'ler, RViz | çerçeve `map`, 0.05 m, transient local, 1 Hz |
| `/<ns>/ground_truth/odom` | nav_msgs/Odometry | Gazebo OdometryPublisher → `ground_truth.launch.py` köprüsü | localization_error | **sadece değerlendirme**: gerçek poz, çerçeve `map`, çocuk `<ns>/base_footprint`, 30 Hz |
| `/<ns>/localization_error` | geometry_msgs/Vector3Stamped | localization_error | RViz/rqt, rapor | x = ileri, y = yanal [m] (gerçek robot çerçevesi), z = açı hatası [rad]; 10 Hz |
| `/<ns>/localization_error/xy` | std_msgs/Float64 | localization_error | rqt_plot | konum hatası [m] |
| `/<ns>/plan` | nav_msgs/Path | planner_server | RViz, fleet | |
| `/<ns>/goal_pose` | geometry_msgs/PoseStamped | RViz | bt_navigator | elle hedef |
| `/<ns>/local_costmap/costmap`, `/<ns>/global_costmap/costmap` | nav_msgs/OccupancyGrid | Nav2 | RViz | |
| `/fleet/robot_status` | campus_delivery_interfaces/RobotStatus | plan_executor (Görev 3; Görev 4 kendi yürütücüsünü yazarsa o) | fleet_manager, diğer robot | 2 Hz, robot başına bir mesaj |
| `/fleet/plans` | campus_delivery_interfaces/DeliveryPlan | fleet_manager | yürütücüler, RViz | |
| `/fleet/depot_mission` | std_msgs/String (JSON) | mobile_depot_manager (Görev 4) | rapor, RViz | hareketli depo görevi: turlar, ETA'lar, teslim edilen/kaçan; transient local |
| `/fleet/blocked_paths` | std_msgs/String | senaryo scripti (Görev 1), elle | closure_manager, fleet_manager | `close:<id>` / `open:<id>`; id'ler `campus_delivery_navigation/config/closures.yaml` |

## 4. Servisler ve aksiyonlar

| İsim | Tip | Sunucu | Kullanım |
|------|-----|--------|----------|
| `/<ns>/navigate_to_pose` | nav2_msgs/action/NavigateToPose | bt_navigator | tek hedef |
| `/<ns>/navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | bt_navigator | çok duraklı (durak bekleme yok) |
| `/<ns>/follow_waypoints` | nav2_msgs/action/FollowWaypoints | waypoint_follower | çok duraklı + durakta bekleme (2 s) |
| `/<ns>/compute_path_to_pose` | nav2_msgs/action/ComputePathToPose | planner_server | **maliyet matrisi** (Görev 4), `planner_id: "GridBased"` |
| `/<ns>/slam_toolbox/save_map` | slam_toolbox/srv/SaveMap | slam_toolbox | harita kaydı (Görev 2) |
| `/<ns>/slam_toolbox/serialize_map` | slam_toolbox/srv/SerializePoseGraph | slam_toolbox | localization modu için |
| `/fleet/submit_requests` | campus_delivery_interfaces/srv/SubmitCargoRequests | fleet_manager | kargo isteklerini gönder, planları al |

Mesaj tanımları: `src/campus_delivery_interfaces/{msg,srv}` — `CargoRequest`, `RobotStatus`, `PlanStop`, `DeliveryPlan`, `SubmitCargoRequests`.

## 5. Konum dosyası (tek doğru kaynak)

`src/campus_delivery_gazebo/config/campus_layout.yaml`

```yaml
boundary:  {x_min, x_max, y_min, y_max, height}      # kampüs sınırı (map_merger ızgarası da buradan)
buildings: {name: [cx, cy, sx, sy, h, yaw]}          # yaw (6. değer) isteğe bağlı, yoksa 0
walls:     {name: [x1, y1, x2, y2, kalınlık, h]}     # hedge_*: çit, steps_*: merdiven
trees:     [[x, y], ...]
benches:   [[x, y, yaw], ...]
locations: {name: {pose: [x, y, yaw], building: str, narrow_only: bool, demo: bool,
                   bays: {robot: [x, y, yaw]}}}        # teslimat/alım noktaları (map çerçevesinde)
robots:    {heavy: {spawn: [x, y, yaw], starts: {station: [x, y, yaw]}}, agile: {...}}
```

- Bu dosya da üretilir: `tools/build_layout.py` (OSM + oryantiring haritası +
  `data/campus_design.yaml`, bkz. [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6). Konum/depo/başlangıç
  değişikliği `campus_design.yaml`'da yapılır.
- Dünya bu dosyadan üretilir: `python3 src/campus_delivery_gazebo/scripts/generate_world.py`
  (üretilen `worlds/south_campus.sdf` elle düzenlenmez).
- `locations` isimleri `CargoRequest.pickup_location/dropoff_location` alanlarında kullanılır.
- `narrow_only: true` → sadece dar geçide sığan robot (agile) gidebilir. Görev 4 bunu ileride
  Nav2 planından otomatik çıkaracak (plan yoksa = uygun değil).
- `demo: true` → "3 tur" senaryosunun yeri ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.8); Görev 4'ün
  rastgele teslimatları (`delivery_candidates`) kullanmaz.
- `starts` → `bringup.launch.py localization:=true start:=<ad>` ile seçilen başka başlangıç pozları.
- Koordinatlar `map` çerçevesinde, metre; orijin = meydan merkezi.

## 6. Parametre dosyaları

| Dosya | Sahibi | İçerik |
|-------|--------|--------|
| `campus_delivery_gazebo/config/bridge_<ns>.yaml` | Görev 1 | Gazebo ↔ ROS topic eşlemesi |
| `campus_delivery_slam/config/slam_toolbox.yaml` | Görev 2 | ortak SLAM parametreleri (çerçeveler launch'ta doldurulur) |
| `campus_delivery_navigation/config/nav2_template.yaml` | Görev 3 | **tek** Nav2 şablonu; `${ns}`, `${robot_radius}`, … |
| `campus_delivery_navigation/config/robots.yaml` | Görev 3 | robot başına yarıçap, hız, ivme, inflation |
| `campus_delivery_tasks/config/fleet.yaml` | Görev 4 | kapasite, hız, başlangıç noktası, maliyet ağırlıkları |

## 7. Python fonksiyon sınırları (Görev 4 ↔ diğerleri)

`campus_delivery_tasks.planning` (ROS'tan bağımsız, birim testli):

```python
Location(name, x, y, yaw=0.0, narrow_only=False)
RobotSpec(robot_id, capacity_kg, speed_mps, fits_narrow, start_location)
Request(request_id, weight_kg, pickup, dropoff, priority=1)          # priority 1..5
Stop(location, action, request_id)                                    # action: "pickup" | "dropoff"
Plan(robot_id, stops, distance_m, duration_s)

load_locations(layout: dict) -> dict[str, Location]
DistanceFn = Callable[[str, str], float]                              # konum adı -> metre
euclidean(locations) -> DistanceFn
Planner(robots, locations, distance: DistanceFn | None, config: PlannerConfig | None)
Planner.plan(requests) -> (dict[robot_id, Plan], list[rejected_request_id])
```

Sözleşme: **robot başına mesafe** gerektiğinde (heavy ve agile farklı yollar kullanabilir) Görev 4,
`DistanceFn`'i `Callable[[robot_id, str, str], float]` olarak genişletecek; Nav2 tabanlı uygulama
`/<ns>/compute_path_to_pose` sonucunun yol uzunluğunu döndürür, plan yoksa `math.inf`.

`campus_delivery_tasks.mobile_depot` (ROS'tan bağımsız) — **hareketli depo** modu: depo = heavy,
zaman çizelgesine göre durak durak gezer; taşıyıcı = agile, en fazla `capacity` koli alır ve
deponun o an park ettiği yerde yeniden yüklenir:

```python
DepotStop(location, arrive_s, depart_s=inf)          # depo [arrive_s, depart_s] arası orada
Delivery(delivery_id, location, parcels=1)
CarrierConfig(capacity, speed_mps, start_location, start_time_s=0, load_time_s=30,
              unload_time_s=10, return_to_depot=False, time_limit_s=2.0)
MobileDepotPlanner(schedule, carrier, distance: DistanceFn, locations).plan(deliveries)
    -> DepotPlan(tours: [Tour(depot_stop, depot_location, arrive_s, load_start_s, depart_s,
                              deliveries, delivery_times_s, end_s, distance_m)],
                 rejected, finish_s, distance_m)
matrix_distance({a: {b: m}}, fallback) -> DistanceFn  # Nav2 yol uzunluğu matrisi (distance_matrix düğümü)
```

Görev dosyası: `campus_delivery_tasks/config/mobile_depot.yaml` (`depot_schedule`, `deliveries`, `carrier`).

`campus_delivery_slam.grid_merge` (ROS'tan bağımsız):

```python
GridSpec(resolution, width, height, origin_x, origin_y, origin_yaw=0.0)
SourceMap(spec, data: np.ndarray[int8] (H, W), pose_in_global: (x, y, yaw))
GridMerger(target: GridSpec).merge(list[SourceMap | None]) -> np.ndarray[int8] (H, W)
```

`campus_delivery_slam.pose_error` (ROS'tan bağımsız):

```python
pose_error(est: (x, y, yaw), true: (x, y, yaw)) -> PoseError(dx, dy, along, cross, xy, yaw)
wrap_angle(a) -> [-pi, pi)      ErrorStats().add(e); .mean .rmse .max
```

`campus_delivery_slam.map_metrics` (ROS'tan bağımsız, harita doğruluğu):

```python
load_map(yaml_path, offset=(0, 0), pad=1.0) -> (grid int8 [-1/0/100], GridInfo)   # map_server .yaml/.pgm
reference_outline(layout: dict, info: GridInfo) -> bool (H, W)    # campus_layout.yaml engellerinin dış çizgisi
compare(grid, ref_outline, res, tol=0.15, region=None) -> MapScore(iou, precision, recall, coverage, mean_dist, ...)
```

## 8. Launch giriş noktaları

| Komut | Ne açar |
|-------|---------|
| `ros2 launch campus_delivery_bringup bringup.launch.py [gui:=false] [rviz:=false] [nav:=false] [fleet:=false]` | hepsi |
| `ros2 launch campus_delivery_gazebo sim.launch.py [gui:=false]` | Gazebo + 2 robot + köprüler |
| `ros2 launch campus_delivery_slam odometry.launch.py [robots:=heavy,agile]` | EKF ×N |
| `ros2 launch campus_delivery_slam slam.launch.py [robots:=heavy,agile] [slam_params:=<yaml>]` | robot_scan_filter + slam_toolbox ×N + map_merger; `slam_params`: `all:` / `<ns>:` altında parametre değişiklikleri (bringup'a da verilebilir) |
| `ros2 launch campus_delivery_slam ground_truth.launch.py [log_dir:=~/campus_delivery_logs] [error:=true]` | değerlendirme: gerçek poz köprüsü + localization_error (CSV) |
| `ros2 run campus_delivery_slam mapping_tour [--ros-args -p robots:="['agile']"]` | Nav2 `/<ns>/follow_waypoints` ile `config/mapping_tour.yaml` haritalama turu |
| `bash src/campus_delivery_slam/scripts/save_maps.sh [klasör]` | `/map` + `/<ns>/map` (.pgm/.yaml) + poz grafikleri (`serialize_map`) |
| `ros2 run campus_delivery_slam map_quality <klasör\|yaml> [--tol 0.15] [--png <klasör>]` | haritayı `campus_layout.yaml` referansıyla karşılaştırır (IoU) |
| `ros2 launch campus_delivery_navigation navigation.launch.py [robots:=heavy,agile]` | Nav2 ×N |
| `ros2 run campus_delivery_tasks fleet_manager` / `demo_requests` | atama servisi / örnek istekler |
| `ros2 launch campus_delivery_tasks mobile_depot.launch.py [mission_file:=...] [distance_matrix_file:=...]` | hareketli depo görevi (heavy = depo, agile = taşıyıcı; plan_executor gerekir) |
| `ros2 run campus_delivery_tasks plan_depot [mission.yaml] [--matrix m.yaml] [--capacity Y]` | aynı planı ROS'suz hesaplayıp yazdırır |
| `ros2 run campus_delivery_tasks distance_matrix --ros-args -p robot:=agile -p use_sim_time:=true` | Nav2 ile konumlar arası yol uzunluğu matrisi (YAML) |

## 9. Ortak kurallar

- Her düğüm `use_sim_time: true`.
- Mutlak topic adları (`/heavy/scan`) parametre dosyalarında, göreli adlar (`cmd_vel_nav`) sadece namespace içinde.
- `cmd_vel` tipi `geometry_msgs/Twist` (Jazzy varsayılanı). Değişirse köprü + Nav2 birlikte değişir.
- Birim: metre, saniye, radyan, kilogram.
