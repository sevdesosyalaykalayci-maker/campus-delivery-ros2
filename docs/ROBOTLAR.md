# Robots: heavy with a Panther body, agile with a Jackal body (Task 1)

On 2026-12-18 the box bodies of both robots were replaced with real bodies taken from open-source robot
descriptions. The choice was made from Task 1's catalogue of outdoor robots (criteria: weather, ground,
payload, campus dimensions and simulation readiness):

- **heavy → Husarion Panther body:** 37 cm off-road tyres, 14 cm ground clearance, 80–120 kg
  payload, −20 °C, IP54/IP66. The strongest wheeled option in snow and mud; the price is a width of 0.85 m.
- **agile → Clearpath Jackal body:** 4-wheel skid steering, 20 kg payload, −20 °C, 2 m/s.
  The caster of the old agile (3 cm ground clearance) would get stuck on grass and cobblestones.
- **Sensors:** 2D LiDAR + IMU (as before). The GNSS added on 2026-12-18 was removed on
  2026-12-21 (§3).

![heavy (Panther body) and agile (Jackal body) in Gazebo](img/robotlar_panther_jackal.jpg)

The robot names and the ROS interface did not change (`heavy`, `agile`, `/<ns>/cmd_vel`, `/<ns>/odom`,
`/<ns>/scan`, `/<ns>/imu`, frames `<ns>/...`): Nav2, the traffic rule, the pedestrians and task assignment
work as before.

## 1. Dimensions

| | heavy (old box) | heavy (Panther) | agile (old box) | agile (Jackal) |
|---|---|---|---|---|
| Body including wheels (length × width) | 1.00 × 0.75 m | 0.81 × 0.85 m | 0.42 × 0.32 m | 0.51 × 0.43 m |
| Nav2 footprint (+3 cm per side; agile Jackal +1 cm) | 1.06 × 0.81 m | 0.87 × 0.91 m | 0.48 × 0.38 m | 0.53 × 0.45 m |
| Wheels | 4 × Ø 30 cm | 4 × Ø 36.5 cm off-road tyres | 2 × Ø 12 cm + caster | 4 × Ø 19.6 cm |
| Ground clearance | 10 cm | 14 cm | 3 cm | 6.4 cm |
| Mass (unloaded) | 63 kg | 55 kg | 8 kg | 18.4 kg |
| LiDAR height, range | 0.68 m, 20 m | 0.51 m, 20 m | 0.26 m, 12 m | 0.29 m, 12 m |
| Cafe garden gate | cannot pass 0.70 m | cannot pass 0.80 m | 0.70 m, 0.16 m margin per side | 0.80 m, 0.175 m margin per side |

The Panther is wider than it is long (the wheels are outside the body). The gate was opened to 0.80 m because
agile became wider (team decision); heavy still does not fit. Both robots reach every stop (the cafe garden
only agile); `build_layout.py` checks this on every run with the footprints in `robots.yaml`.

## 2. How they were modelled

Only the **body, the wheel geometry and the meshes** were taken from the manufacturers' descriptions; drive and
sensors stay with our own macros (`urdf/common.xacro`):

- `urdf/heavy.urdf.xacro`: the Panther's `base.dae` body and WH01 off-road wheels; wheelbase,
  wheel positions, wheel radius and masses from the Panther description. The body collision is the
  bounding box of the Panther's collision mesh (fast, and a shape the pedestrians can read). On top there is a
  cargo basket (visual only, §7) and at the front a LiDAR mast.
- `urdf/agile.urdf.xacro`: the Jackal's body, off-road wheel and fender meshes; dimensions and
  mass from the Jackal description. The fenders are blue, agile's colour.
- Drive: Gazebo DiffDrive (4 wheels, skid steering); the manufacturers' ros2_control drive was not used,
  because the velocity chain (`traffic_manager`, `collision_monitor`) relies on `cmd_vel` → DiffDrive.
- The meshes are in `meshes/panther/` and `meshes/jackal/`, each next to its own license;
  source repository, commit and changes are listed in `meshes/SOURCES.md`. Husarion is Apache-2.0, Clearpath
  BSD-3-Clause; both are compatible with the project's Apache-2.0 license. Our robots are not products of these
  companies and are not endorsed by them; only the geometry of their open descriptions is used.

## 3. GNSS (removed, 2026-12-21)

On 2026-12-18 a Gazebo `navsat` sensor (`/<ns>/gps/fix`, `sensor_msgs/NavSatFix`,
frame `<ns>/gps_link`, 10 Hz, 0.5 m horizontal noise) was added to both robots, and a global position
(`<spherical_coordinates>`, centre of the South Square, 41.0835749 N, 29.0525287 E) to the world.
No node used this position: Task 2 solved localization without GNSS, with AMCL `max_beams` 360.
On 2026-12-21 the team decided to remove it from the robots and the world:

- `urdf/common.xacro`: the `gnss` macro was deleted; `heavy.urdf.xacro`, `agile.urdf.xacro`: the antenna
  (`gps_link`) and comments.
- `config/bridge_heavy.yaml`, `bridge_agile.yaml`: the `/<ns>/gps/fix` bridge.
- `scripts/generate_world.py`: the NavSat system and `<spherical_coordinates>`; `south_campus.sdf`
  was regenerated (no other difference).
- The latitude/longitude tools of the campus plan (`data/campus_frame.yaml`, `tools/campus_geo.py`) stay:
  they draw the map from OpenStreetMap and are not a robot sensor.

Test results without GNSS:
[results/2026-12-21_gorev1_gnss_yok_sonuclar.csv](results/2026-12-21_gorev1_gnss_yok_sonuclar.csv).

## 4. Odometry measurement and calibration

One possible reason for heavy losing its position on the west road in earlier runs was that the wheel odometry
measures the path too short. This was measured: on a flat test ground the robot got constant commands, and
`/<ns>/odom` (wheel odometry) was compared with the true position in Gazebo (20 m straight, 360° turn in place,
180° arc).

| | straight: true / odometry | turn in place: true / odometry | arc: true / odometry |
|---|---|---|---|
| heavy, before calibration (effective track 0.84 m) | 1.000 | 0.839 | 0.832 |
| heavy, after (effective track 1.00 m) | **1.000** | **0.994** | **0.995** |
| agile, before calibration (effective track 0.48 m) | 1.000 | 0.902 | 0.924 |
| agile, after (effective track 0.53 m) | **1.000** | **1.001** | **1.002** |

- When driving straight, the odometry matches the true path exactly: **the path is not measured too short** (at
  least on flat ground and with these robots).
- In skid steering the wheels slip sideways, so the robot turns more slowly than its geometric track
  (heavy 0.697 m, agile 0.376 m) suggests. The effective track given to DiffDrive was set from the
  measurement; command, odometry and true turn now agree.

## 5. End-to-end run

Saved map + AMCL, demo scenario, 14 pedestrians, headless, on a laptop (2026-12-18):

| Robot | Stops | Goals (succeeded / total) | Distance | Contacts | Near misses |
|---|---|---|---|---|---|
| agile (Jackal) | **6/6** | 4 / 4 | 314 m | 1 (pedestrian, 0.03 m) | 3 |
| heavy (Panther) | **5/6** | 4 / 11 | 561 m | 6 (pedestrian, at the dining hall stop) | 6 |

- agile entered the cafe garden through the 0.80 m gate without any recovery behaviour.
- heavy completed every stop except the Rectorate (`engineering`). On the west road to the Rectorate, around the
  roundabout, it lost its position again (error from 1 m to 6.8 m, then 19–58 m); about 70 s later AMCL
  recovered by itself in front of the Rectorate and heavy completed the remaining stops.
- While approaching the `dining_hall` stop, heavy and `ped_6`, a pedestrian looking at a phone whose route
  crosses the stop, blocked each other for about 100 s; 6 contacts were counted during Nav2's recovery
  motions (deepest −0.08 m). In earlier runs heavy never reached this stop, so this was seen for the first
  time; it cannot be called specific to the Panther.
- CSV: [results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv](results/2026-12-18_gorev1_panther_jackal_nav_metrics.csv).

**Why the position is lost on the west road.** The odometry is now correct (§4), but the loss continued.
heavy was placed at four points of the road, and its real LiDAR scan was compared with rays cast into the
plan map from the same pose:

| Place | Rays (of 720) that hit something within 20 m | Matching the map |
|---|---|---|
| west road (−54.5, 22) | 152 | 145 |
| west road (−57, 15.5) | **45** | 41 |
| west road (−59.5, 9.5) | **70** | 68 |
| west road (−60.2, 3) | **71** | 67 |
| depot road (−43, 70) | 458 | 429 |
| square (0, 0) | 146 | 143 |

![heavy's scan on the west road (−57, 15.5): only 45 of 720 rays hit something (green: matching the map)](img/bati_yolu_lidar_taramasi.png)

The map agrees with the world; the problem is that the place really is empty for a 2D LiDAR: a wide asphalt
junction with only one staircase, one hedge corner and one building corner within 20 m. AMCL used only 60 of
the 720 rays (`max_beams: 60`), which left 3–6 useful measurements there. The suggestions to Task 2 were many
more rays for heavy and fusing GNSS into the position estimate. Task 2 chose the number of rays (360); GNSS was
not used and was removed on 2026-12-21 (§3).

## 6. Effect on the files of the other tasks

- **Task 3:** `robots.yaml` (body, footprint, `robot_radius`), `test_template.py` (gate 0.80 m; the
  "length ≥ width" assumption was removed because the Panther is wider than long), `closures.yaml` and the gate
  and footprint dimensions in `interfaces/navigation.md` §7. Inflation, speeds and other Nav2 settings were not
  touched in this step.
- **Task 2:** the plan map and the mapping tour were regenerated for the 0.80 m gate; `robot_specs`
  reads the new dimensions from `robots.yaml` by itself, and the expected values in its test were updated;
  dimensions in the description of `tour_planner.py`. GNSS was removed on 2026-12-21 (§3).
- **Task 4:** no change (location names and positions are the same).

## 7. Cargo baskets (for the presentation and video, 2026-12-18)

![heavy and agile with baskets carrying parcels](img/robotlar_sepetli.jpg)

Each robot has a basket with representative parcels on top (heavy: 0.48 × 0.46 m,
0.26 m high, orange rim, 5 parcels; agile: 0.24 × 0.23 m, 0.15 m high, blue rim, 3 parcels).
On heavy the basket is behind the LiDAR mast, on agile behind the LiDAR. Macros: `cargo_basket` and `parcel` in
`urdf/common.xacro`.

**It does not affect SLAM or navigation:**

- Basket and parcels are visual only: no collision shape and no mass (Gazebo merges them into the body;
  the mass in the Gazebo model is the same with and without the basket: heavy 55.25 kg, agile 18.68 kg,
  including sensors).
- The baskets are higher than the LiDAR plane (0.61 m on heavy, LiDAR at 0.51 m; 0.45 m on agile, LiDAR at
  0.29 m). Gazebo's LiDAR sees visuals, so the basket visuals carry a visibility flag
  (`cargo_flag`, 16) that the LiDARs of both robots exclude
  (`<visibility_mask>`). No LiDAR sees its own basket or the other robot's;
  scans, SLAM, AMCL and Nav2 are the same as without baskets.
- Measured (2026-12-18, Gazebo): if the basket were visible, the rear rays would hit something at 0.1–0.6 m;
  the closest reading in the rear 60° sector is 16.5 m on heavy and 5.7 m on agile (open area).
- The Gazebo GUI, the photo cameras and RViz (robot_description) show the basket.
