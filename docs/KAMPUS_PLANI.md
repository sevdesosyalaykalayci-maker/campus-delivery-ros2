# Scaled plan and world of the South Campus (Task 1)

How the simulation world was fitted to the real South Campus. §1–5 describe the plan (scaled plan + table of
building corner coordinates), §6 the real-scale Gazebo world generated from it.

![South Campus simulation area](img/kampus_plani.jpg)

## 1. Sources and attribution

| Source | Used for | Attribution / file |
|---|---|---|
| **OpenStreetMap** (Overpass, data of 2026-12-11) | Building polygons, roads and footpaths, stairs. The only source for the position and shape of the buildings. | © OpenStreetMap contributors, [ODbL 1.0](https://www.openstreetmap.org/copyright). `src/campus_delivery_gazebo/data/osm/south_campus.osm.json` |
| **Boğaziçi University orienteering map** (OpenOrienteering Mapper, 1:4000) | Details missing in OSM: trees, walls and hedges, pavement / grass / vegetation borders; background of the plan image. | Mapper Büşra Nur Kulakoğlu (December 2017), update Mehmet Akif Öğrenir (March 2026). Used with the support of our orienteering friends. `src/campus_delivery_gazebo/data/orienteering/bogazici_guney_oryantiring.pdf` |
| Google satellite image | Visual check only; no data was extracted from the image. | — |

## 2. Coordinate frame

- **Axes:** x = east, y = north (ENU, REP-103), metres. The Gazebo world and the ROS `map` frame
  use the same axes.
- **Origin:** the centre of the South Square, i.e. the point where its five footpaths meet (OSM node
  1745943277: 41.0835749 N, 29.0525287 E). In the schematic world the origin was also the centre of the square.
- **Transformation:** local tangent plane on WGS84 (`tools/campus_geo.py`); over a few hundred metres the error is
  below a millimetre, so no map projection library is needed.
- **Simulation area (window) of the first real-scale world:** x −240…90, y −215…100 → **330 × 315 m** (~15
  times the schematic world). It contains the South Square and the buildings around it, Perkins / Anderson /
  Computer Center, the road down past the Rectorate, the Güney Yemekhane (South Dining Hall) – Natuk Birkan side,
  and the winding road down to y = −215. The window was reduced later (§6.6).

The values are in `src/campus_delivery_gazebo/data/campus_frame.yaml`.

## 3. Fitting the orienteering map to OSM

The PDF is a single image (no vector layer); it is processed at 300 dpi (1 pixel ≈ 0.34 m).
No control points were picked by hand (`tools/georef_orienteering.py`):

1. The grey building areas of the map (RGB 124–128) and the OSM building polygons become two separate masks.
2. Coarse search: scale 1:3000–1:6000, rotation ±12°, shift by template matching (2 m/pixel).
3. Fine tuning: affine transformation with OpenCV ECC (scale, rotation, shear, shift), 1 m and 0.5 m/pixel.
4. Accuracy: overlap of the two masks inside the window (IoU) and the centre offset of individual buildings.

Result (`src/campus_delivery_gazebo/data/orienteering/georef.yaml`):

- **Scale 1:4008** (the map is printed at 1:4000); map-up is rotated **2.1° east** of true north;
  shear 0.6°.
- For the 22 buildings matched one to one, the **median centre offset is 1.9 m**. The large buildings around the
  square (Perkins, Anderson, Rectorate, Albert Long Hall, Washburn, 1. Erkek Yurdu) are within 1–3 m.
- 10–13 m offset: Dodge Hall, Rector's Residence, Natuk Birkan. There, either the map draws adjacent buildings as
  one block or the two sources really differ (one of the map's own "drawn wrong, to be corrected"
  notes points at the Natuk Birkan – Sloane side).
- 9 OSM buildings are not on the map: buildings outside the campus boundary, and the Aşiyan Museum of the
  Istanbul municipality, which the mapper removed.

**Decision:** position and shape of the buildings come from OSM. The orienteering map is used for details missing
in OSM (trees, walls, ground type) and for checking. The general offset of ~2 m may need a local correction for
small objects such as trees.

## 4. Plan image

The image above (`docs/img/kampus_plani.jpg`): in the background the orienteering map rotated north-up,
red lines are OSM buildings, the blue frame is the simulation area, orange dots are dining halls
and cafes, 50 m grid.

## 5. Table of buildings and roads

All corner coordinates are in [kampus_binalari.csv](kampus_binalari.csv) (OSM id,
corners, smallest rotated rectangle, orienteering offset; the column names are Turkish). The table below gives the
smallest rotated rectangle of each building; **"Rectangle fit"** = building area / rectangle area. "At the edge" =
part of the building is outside the window. An empty "Orienteering offset" means that the map draws the building as
one block with its neighbours, so a one-to-one comparison was not possible. The table belongs to the first
330 × 315 m window (§2).

<!-- uretilen:basla -->
| Building | Centre (x, y) m | Size m | Angle ° | Corners | Rectangle fit | Orienteering offset m |
|---|---|---|---|---|---|---|
| Perkins Hall | (-166.5, 39.0) | 88.3 × 24.1 | -10.0 | 9 | 0.97 | 1.9 |
| Natuk Birkan Building | (-48.5, -114.2) | 48.5 × 33.3 | -41.5 | 18 | 0.87 | 10.1 |
| 1. Erkek Yurdu | (46.4, -39.9) | 36.0 × 35.8 | 48.9 | 4 | 1.0 | 2.3 |
| John Freely (at the edge) | (-104.1, 83.1) | 44.0 × 35.8 | 81.0 | 16 | 0.67 | 1.0 |
| Social Hall | (32.4, 37.2) | 52.5 × 22.4 | -42.0 | 13 | 0.79 |  |
| Anderson Hall | (-98.2, 14.6) | 42.5 × 27.2 | 80.0 | 8 | 0.75 | 2.8 |
| Bilgi İşlem Merkezi | (-194.4, -18.1) | 31.4 × 27.8 | -10.9 | 8 | 0.94 | 1.1 |
| Kız Yurdu | (-61.4, 60.7) | 36.5 × 21.8 | -8.0 | 5 | 1.0 | 2.3 |
| Albert Long Hall | (8.9, -60.2) | 30.9 × 25.3 | 48.8 | 8 | 0.87 | 1.0 |
| Washburn Hall | (63.4, 3.6) | 32.9 × 25.2 | 48.7 | 12 | 0.75 | 2.0 |
| Sociology and Psychology Building | (-8.5, -152.6) | 36.7 × 15.0 | 22.7 | 5 | 1.0 | 1.6 |
| Rektörlük Binası | (-75.3, -47.4) | 30.1 × 18.1 | 50.8 | 5 | 1.0 | 0.7 |
| Dodge Hall | (23.2, 45.7) | 29.7 × 16.1 | -42.0 | 5 | 0.99 | 13.2 |
| Rektörlük Konutu (at the edge) | (-248.3, 11.5) | 28.5 × 17.8 | -4.2 | 11 | 0.79 | 11.3 |
| Hülya Bozkurt Güzel Sanatlar Atölyesi | (-61.7, -153.8) | 28.6 × 16.4 | -43.3 | 6 | 0.77 | 5.6 |
| Kreş | (-1.7, 83.9) | 18.6 × 18.4 | 89.0 | 4 | 0.97 | 1.1 |
| Atatürk İlkeleri ve İnkılap Tarihi… | (43.9, -150.5) | 16.3 × 14.9 | 47.3 | 4 | 1.0 | 1.4 |
| Sosyal Bilimler Enstitüsü | (-11.6, -87.3) | 26.8 × 8.4 | -24.3 | 4 | 1.0 | 0.5 |
| Aşiyan Müzesi | (77.6, -101.9) | 14.1 × 13.2 | -41.6 | 4 | 1.0 | not on the map |
| Park 1 (at the edge) | (-29.0, 106.5) | 16.9 × 9.8 | 78.0 | 4 | 1.0 | not on the map |
| Teknoloji Transfer Ofisi | (-157.8, -36.8) | 13.4 × 10.6 | 20.0 | 4 | 1.0 | 1.3 |
| Mithat Alam Film Merkezi | (-185.1, -68.7) | 16.7 × 9.2 | -20.5 | 6 | 0.87 | 5.4 |
| OSM 162852678 | (-66.0, -83.8) | 38.2 × 19.2 | 48.5 | 4 | 1.0 |  |
| OSM 1318604578 | (34.2, -194.0) | 22.5 × 21.0 | 29.6 | 4 | 1.0 | not on the map |
| OSM 1318604579 (at the edge) | (11.2, -204.7) | 22.5 × 21.0 | 29.7 | 4 | 1.0 | not on the map |
| OSM 162852660 | (58.2, 57.8) | 43.1 × 9.1 | -8.6 | 4 | 1.0 | 1.9 |
| OSM 738177370 | (30.2, 88.0) | 15.8 × 15.6 | -4.6 | 4 | 1.0 | 1.5 |
| OSM 1322131457 | (-229.2, -90.4) | 17.6 × 8.9 | -31.6 | 4 | 0.96 | not on the map |
| OSM 746788640 | (-88.2, -132.8) | 9.1 × 8.7 | 51.2 | 4 | 1.0 | not on the map |
| OSM 1322132545 | (-196.5, -108.8) | 9.3 × 8.0 | -57.6 | 6 | 0.86 | not on the map |
| OSM 746783197 | (-65.4, 36.3) | 7.7 × 3.3 | -4.4 | 5 | 1.0 | 1.9 |
| OSM 746789615 (at the edge) | (89.2, 63.0) | 4.7 × 4.7 | 70.7 | 4 | 1.0 | not on the map |
| OSM 746788644 | (-39.4, -79.9) | 4.3 × 4.2 | 50.5 | 4 | 1.0 | not on the map |

| Road type (OSM) | Length inside the window |
|---|---|
| service road (`service`) | 2319 m |
| footpath (`footway`) | 1548 m |
| stairs (`steps`) | 509 m |
| residential road (`residential`) | 193 m |
| unclassified road (`unclassified`) | 50 m |

Scale 1:4008, map-up rotated +2.1° from true north; overlap of the building masks (IoU) 0.669; for the 22 buildings matched one to one, centre offset median 1.91 m, 90% 9.64 m, max 13.2 m.
<!-- uretilen:bitir -->

## 6. Real-scale Gazebo world

![Gazebo world from above](img/dunya_ustten.jpg)

![South Square in Gazebo](img/dunya_meydan.jpg)

`config/campus_layout.yaml` is no longer written by hand: `tools/build_layout.py` generates it from OSM, the
orienteering map and the hand-maintained design file `data/campus_design.yaml`.
The world (`worlds/south_campus.sdf`) is still generated from this file with `scripts/generate_world.py`.

| | Schematic world | Real-scale world |
|--|--|--|
| Area | 90 × 76 m | 330 × 315 m (x −240…90, y −215…100) |
| Buildings | 7 boxes | 26 real buildings → 42 rotated boxes, + depot |
| Obstacles | 5 walls, 15 trees, 6 benches | 836 hedge segments, 36 stairs, 13 OSM walls, 5 garden walls, 48 trees |
| Number of models | 46 | 124 (hedges and stairs are one model) |
| Startup (headless) | – | ~6 s; real-time factor ~0.95 with two robots |

### 6.1 How it is generated

1. **Ground classes** (`tools/ground_classes.py`): the orienteering map is transformed into the campus frame at
   0.25 m/pixel, and each pixel is classified by the closest symbol colour: pavement (beige),
   open area/grass (yellow), vegetation (green, shrubs), forest/empty (white), no entry (olive).
   Line symbols (contour lines, black edges) take the class next to them; the striped
   "hard to cross vegetation" symbol becomes plain shrubs.
2. **Roads** from OSM: roads are asphalt (4–6 m), footpaths always stay drivable with a width of 1.6 m,
   even where the map shows vegetation. Two Bebek streets outside the campus were left out.
3. **Buildings** from OSM footprints: the rectangle with the smallest area; buildings that fill less than 93% of
   the rectangle (L and U shapes) are split into at most 4 boxes. Height from the number of floors (or from the
   area). 5 buildings outside the campus (houses on the Bebek side, the Aşiyan Museum) were left out.
4. **Non-drivable area** (vegetation, forest, closed gardens): a hedge along its border, 1.0 m high and 0.4 m
   thick. The world is flat but the real campus is sloped: the hedges stop the robot from cutting across a slope
   or shrubs, and both LiDARs see them. No Task 3 keepout layer is needed.
5. **Stairs** (OSM `highway=steps`): obstacles 1.6 m wide and 0.8 m high; ends that reach into a road are cut.
6. **Trees**: the individual tree symbols of the map (green rings); those close to roads, buildings and
   stops are skipped.
7. **Ground texture** (`tools/ground_texture.py`): a single JPEG made from the class map, 4096 × 3910 pixels
   (~8 cm): asphalt, paving stones, grass, shrubs, forest soil. `generate_world.py` stretches it over the
   boundary as one plane (path relative to the world file, no extra environment variable needed).

### 6.2 The winding road

On the map, the road from the Rectorate down to the Bebek gate has many sharp bends with a radius of ~3–4 m, ~10 m
apart. In the `switchback` region of `data/campus_design.yaml` it is replaced by an easier road of the same kind:
5 m wide, 6 legs 14 m apart, turns with a 7 m radius and a slight lateral curve in the legs; the last turn goes
down to the campus boundary with a 5 m radius. The slope between the legs stays shrubs (with hedges), so the robot
cannot cut the bends. This road is outside the current, smaller window (§6.6).

![The winding road in Gazebo](img/dunya_viraj.jpg)

### 6.3 Locations

The location names did not change (the settings and tests of the other tasks use them); each location got a
`building` field that names the real building. The pose is computed 2 m in front of the corresponding facade,
facing the building (`near` / `toward` / `shift`). The table shows the first real-scale world; `engineering`,
`dining_hall` and `kare_blok` moved later (§6.6).

| Key | Real place | Pose [x, y, yaw] |
|--|--|--|
| `distribution_center` | Cargo distribution center (north of Kız Yurdu, open yard) | [-60.0, 91.5, -1.57] |
| `albert_long_hall` | Albert Long Hall | [-1.2, -49.6, -0.72] |
| `dining_hall` | Güney Yemekhane (South Dining Hall) | [-80.0, -99.6, 0.85] |
| `engineering` | Faculty of Engineering (Perkins Hall) | [-183.1, 27.3, 1.40] |
| `student_center` | Student Activities Building (Social Hall) | [40.3, 47.7, -2.30] |
| `library` | Faculty of Management (Washburn Hall) | [53.0, 12.2, -0.72] |
| `kare_blok` | Natuk Birkan Building | [-27.0, -132.0, 2.42] |
| `garden_cafe` | COFFEE 1863 garden (agile only) | [71.0, -25.2, 0.75] |

- `library` and `kare_blok` are not a real library / Kare Blok; they are keys kept for compatibility and were
  placed in front of Washburn Hall and Natuk Birkan.
- **Distribution center:** the campus has no real cargo depot. A red 6 × 4 m building was placed in the open yard
  north of Kız Yurdu; the loading bays (`bays`) are in front of the building as in the schematic world.
- **Start points:** heavy [-62.0, 82.0, 0.0], agile [-56.0, 82.0, 0.0] (yaw 0, facing east); at least 9 m from the
  depot's corners and 6 m apart.
- **Narrow passage:** the closed garden next to COFFEE 1863 became a walled cafe garden of 18 × 14.5 m;
  its only entrance is 0.80 m wide (0.70 m until 2026-12-18), so only agile fits
  (`garden_cafe`, `narrow_only`).
  The design file also supports `bollards` (a row of posts) for further narrow passages; they are not used
  at the moment.
- On every run, `build_layout.py` checks whether both robots can reach every location
  (flood fill on an obstacle map inflated by the robot width); `test/test_world.py` runs the same
  check as a test.

### 6.4 Format change and effect on the other tasks

- A **yaw** was added as the 6th value of the `buildings` rows: `[cx, cy, sx, sy, h, yaw]`.
  Task 2's `map_metrics.reference_occupancy` was updated to read the yaw and to compute each obstacle only
  in the cells around it (0.6 s on a grid of 42 M cells).
  Task 4's `mobile_depot.clear_of_buildings` ignores the yaw (it assumes axis-aligned buildings);
  it works, but the depot's clearance stays coarse at rotated buildings.
- The files of the other tasks that carried coordinates of the schematic world were moved to the new one (§6.5).
- The area grew ~15 times: at a resolution of 0.05 m the whole boundary is 6640 × 6340 ≈ 42 M cells. In a trial
  (headless Gazebo + SLAM of two robots + `map_merger`, 2026-12-11) the merged `/map` was 6640 × 6340
  cells (~42 MB every second) and the real-time factor fell from ~0.95 to 0.5–0.75. For the `map_merger`
  grid and the Nav2 global costmap, 0.10 m is recommended (4 times fewer cells; decision of Tasks 2 and 3).
  The `resolution` parameter of `map_merger` is not exposed in `slam.launch.py`.
- Task 2's `make_tour` tool did not finish in the new world: for each candidate point it kept a visibility grid
  the size of the whole campus (thousands of candidates × 10 M cells). `tour_planner`
  now computes visibility in a window around the candidate and stores only the cell indices;
  the algorithm is the same, and its output in the schematic world is identical (§6.5).
- The world is flat; there is no real slope. Slopes are represented by hedges.

### 6.5 Files of the other tasks that were moved

The ids (zone, pedestrian and location names) and scenarios did not change; only the coordinates were moved to
their counterparts in the new world.

![Closable paths, slow zones, pedestrian routes and depot bays in the new world](img/dunya_ekip_bolgeleri.jpg)

| File (owner) | In the new world |
|---|---|
| `closures.yaml` (Task 3) | `square_center`: the path junction in the middle of the square park · `garden_gate`: the 0.80 m gate of the cafe garden (fence 0.6 m outside the gate) · `east_walkway`: the walkway south of the Perkins entrance (the asphalt stays open) · `albert_lawn`: the lawn in front of Albert Long Hall |
| `speed_zones.yaml` (Task 3) | `campus_square`: the middle of the square park (50 × 45 m) · `distribution_center`: in front of the depot, containing both bays · entrance zones around the location pose, 7 m deep × 12 m along the facade: Social Hall, Güney Yemekhane, Washburn (off at start) |
| `pedestrians.yaml` (Task 3) | the same six roles: crossing the depot exit lane, walking north–south and diagonally on the square (inattentive), passing in front of the cafe gate, passing 2 m from the Social Hall and dining hall entrances |
| `bays.yaml` (Task 3) | the same as the depot bays in `campus_layout.yaml` (the layout wins); `test_barriers.py` now reads the depot wall from the layout |
| `mapping_tour.yaml` (Task 2) | generated with `make_tour` (below) |
| `maps/campus.pgm/.yaml` (Task 2) | plan map: the map a perfect SLAM would produce, 0.10 m (`map_quality --export-plan --plan-resolution 0.1`); not a SLAM run, to be replaced by a saved map once the new world is mapped |

Check: the closest distance of the pedestrian routes to obstacles is 2.0 m, and 3.9 m to the cafe
gate; when each closable path is closed one at a time, both robots still reach all their locations
(with `garden_gate` closed, agile cannot reach the cafe, as expected).

Why the saved map is 0.10 m: AMCL builds a distance table for every map cell
(~16 bytes/cell). At 0.05 m, 42 M cells take ~670 MB per robot; at 0.10 m, 10.5 M cells take
~170 MB. The file is 10.5 MB, ~0.14 MB compressed in git. SLAM keeps working at 0.05 m.

First end-to-end run (saved map + AMCL, demo scenario, 2026-12-12): agile 6/6 stops
(including the cafe garden), heavy 5/6, 0 collisions. The moved zones, pedestrians and bays
worked in the scenario. heavy's route to the dining hall hit the planner's search limit; agile had trouble
near `kare_blok`, in the narrow gap between a hedge and the stairs.

### 6.6 Small world: only the South Square area, and walking people (2026-12-17)

The team asked for a smaller map. The world window is now x −100…90, y −80…100 m (190 × 180 m,
33% of the old world, `data/campus_frame.yaml`): the depot and Kız Yurdu in the northwest, Kreş and
the Heritage Museum in the north, the Health Center, Social/Dodge Hall, Washburn, 1. Erkek Yurdu and the cafe
garden in the east, Albert Long Hall in the south, the Rectorate and the eastern part of Anderson Hall in the west.
Perkins, the rest of Anderson, most of Güney Yemekhane, Natuk Birkan and the winding road are
outside. Buildings, walls and stairs that cross the window border are cut there
(`build_layout.py`: `clip_to_window`, `clip_line_to_window`); before, buildings were either taken or dropped
completely depending on their centre, and walls and stairs with one end outside were dropped. The first version of
the window started at x −80; on the same day it was extended 20 m to the west (see "Extension to the west" below).

![Small world: delivery points, closable paths, slow zones and the routes of 14 pedestrians](img/dunya_meydan_yayalar.jpg)

| | Wide world | Small world |
|---|---|---|
| Area | 330 × 315 m | 190 × 180 m |
| Building boxes / hedge segments / stair segments / trees | 43 / 836 / 36 / 48 | 27 / 277 / 12 / 29 |
| Gaps narrower than 1.3 m between a hedge and an obstacle | 90 | 32 |
| Plan map (0.10 m) | 3320 × 3170 cells, 10.5 MB | 1920 × 1820 cells, 3.5 MB |
| Mapping tour, surface seen | heavy 65%, agile 46% (60 points each) | heavy 81%, agile 79% (60 points each) |
| Pedestrians | 6 orange cylinders | 14 walking people |

**Locations.** The names stayed the same (code and scenarios of the other tasks use them); the three that fell
outside the window moved to buildings inside, the other five stayed in place:

| Location | In the wide world | In the small world |
|---|---|---|
| `engineering` | Perkins Hall | Rectorate, northeast facade facing the square |
| `dining_hall` | Güney Yemekhane | 1. Erkek Yurdu, northwest facade facing the square |
| `kare_blok` | Natuk Birkan | Kreş, south facade facing the road |

Both robots reach every location; only agile can enter the cafe garden (unchanged).

**Files of the other tasks that moved:** `closures.yaml` `east_walkway` → the pavement northwest of the
Rectorate (the asphalt stays open); `speed_zones.yaml` `dining_hall_entrance` → the entrance of 1. Erkek Yurdu
(7 m × 12 m, same rule as the other entrances); `pedestrians.yaml` 14 pedestrians; `mapping_tour.yaml` and
`maps/campus.*` were regenerated. `bays.yaml`, the scenarios and Task 4's files did not change
(they only use location names). The note in `scenarios/depot.yaml` that `east_walkway` is at the edge of the depot
stop no longer holds: the new zone is ~10 m from the `engineering` stop.

**Walking people** (`campus_delivery_gazebo`):

- `models/walking_person`: "Walking actor" from Gazebo Fuel (chapulina, CC0 1.0, 2.3 MB Collada,
  with a walking animation). It is stored in the repository; the simulation does not need the internet.
- `src/pedestrian_walker.cc`: a Gazebo system (C++) that moves each person back and forth along a route.
  The animation advances with the distance walked, so the feet do not slide. The behaviour is the same as in
  Task 3's `pedestrian_sim`: an attentive pedestrian waits when a robot is in front, one looking at a
  phone keeps walking but stops before entering the robot's body. One difference: a pedestrian who has waited
  longer than 8 s turns around and walks the route the other way; otherwise the waiting pedestrian and the robot
  waiting for them would block each other forever (in the first trial heavy was stuck with `ped_11` on the depot
  road for 160 s). The robot bodies are read from the robots' own collision shapes, so this file does not change
  with a new robot design.
- `launch/pedestrians.launch.py`: adds every entry of `pedestrians.yaml` to the running simulation as a person
  and bridges their positions to `/pedestrians/poses` (10 Hz, `map` frame);
  `nav_metrics` uses them.
- Start: `ros2 launch campus_delivery_navigation pedestrians.launch.py` (Task 3's file;
  people are now the default, `actors:=false` gives the old cylinders). `scenario.launch.py`
  starts both with `pedestrians:=true`. There are no pedestrians during mapping (`sim.launch.py` alone
  does not add people).
- The people are visual only: the LiDARs see them, the physics does not (a robot cannot push them; a contact
  counts as a collision in `nav_metrics`). Measured: heavy (0.68 m, hip) and agile (0.26 m, leg) saw `ped_1`
  walking in front of the depot from 8–14 m in 14 of 14 scans.
- Bug and fix: after the system has started, Gazebo's "create" service writes the person's position once
  more; the position was added twice and the people were drawn outside the world. The system now resets
  this position in the first step.

![Gazebo: people walking on the square](img/dunya_yayalar_meydan.jpg)

![Gazebo: heavy (orange), agile (blue) and a walking pedestrian in front of the depot](img/dunya_yayalar_depo.jpg)

**End-to-end runs** (saved map + AMCL, demo scenario, 14 pedestrians, headless, on a laptop;
the first four runs used the x −80 window; from run 3 on, the true robot positions were recorded too):

| Run | agile stops | heavy stops | Collisions | Near misses | What happened |
|---|---|---|---|---|---|
| 1 | 4/6 | 1/6 | 1 (agile) | 3 | agile got stuck in front of the cafe gate; heavy lost its position on the road to the Rectorate |
| 2 | 6/6 | 2/6 | 1 (agile, Albert Long Hall) | 3 | heavy delivered to the Rectorate and lost its position on the way back |
| 3 | 6/6 | 1/6 | 0 | 3 | heavy and `ped_11` waited for each other on the depot road for 160 s; then heavy lost its position at the junction |
| 4 (pedestrians turn around) | 5/6 | 4/6 | 2 (heavy, library road) | 7 | no mutual waiting (longest stop next to a pedestrian 12 s); agile failed at the cafe gate with a position error of 1–1.5 m; heavy lost its position at the junction, recovered by itself and made the depot and library deliveries, but ran out of time for the dining hall |

The robots did not hit pedestrians (closest in run 4: 0.68 m from heavy's centre). The collisions
happened away from pedestrians, with a position error of ~1 m. The main obstacle is localization: on the west road
from the depot to the Rectorate, around the roundabout, heavy loses its position in every run; for agile to pass
the 0.70 m cafe gate, the position error must be below 0.16 m. In the wide-world run of 12 December agile reached
6/6 and heavy 5/6; in that run the pedestrians were cylinders and heavy's route did not pass through this area.
CSV (run 4): [results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv](results/2026-12-17_gorev1_kucuk_dunya_yayalar_nav_metrics.csv).

**Extension to the west (same day).** Comparing the map with the wide world showed a generator bug:
walls and stairs touching the window border were dropped instead of being cut. The 3 stairs and 1 wall
next to the west road (x −63…−84, y 0…48) were missing in both the world and the map; around (−57, 15)
only 67 occupied cells were left within 20 m (heavy's LiDAR range), compared with 218 in the wide world.
Fix: walls and stairs are cut at the border, and the window was opened 20 m to the west (x −100; the eastern part
of Anderson Hall and the hedges and stairs on that road are inside). At the same point there are now 218 occupied
cells, i.e. the area is the same as in the wide world. Locations, pedestrians and zones stayed in place; the plan
map and the mapping tour were regenerated (the overview above shows the new window).

| Run | agile stops | heavy stops | Collisions | Near misses | What happened |
|---|---|---|---|---|---|
| 5 (x −100) | 6/6 | 1/6 | 0 | 2 (agile) | agile passed the cafe gate without recovery behaviour (mean position error within 3 m of the gate 0.19 m; 0.58 m in run 4); heavy lost its position at the same place again: while turning at the junction the error grew from 0.6 m to 7 m, followed by a wrong jump of 43 m |
| 6 (x −100; recovery particles + 120 rays in heavy's AMCL) | 6/6 | 2/6 | 0 | 2 (agile) | heavy delivered to the Rectorate over the west road (on the way there the error rose to 3.9 m and fell back to 0.6 m); on the way back over the same road it rose from 1 m to 5 m, then to 10–15 m, and the remaining goals failed |

In run 6, two suggested AMCL settings were given to heavy while it was running, without touching the files
(`ros2 param set`). This restarts the particle filter from (0, 0): in the first attempt
heavy believed it was 100 m away and could not leave the depot (not counted); in the second the start position
was set again with `/heavy/initialpose`. Result: the world fix made the area the same as in the wide world,
but it does not explain heavy's position loss. According to the true position record, while heavy drives fast
on that road (~0.7 m/s) the AMCL estimate advances only 83–97% of the true path: the hedges along the
road correct sideways drift but do not fix the position along the road, so the estimate depends on the wheel
odometry and falls behind. heavy is skid-steer, and its odometry might measure the path too short. The recovery
particles helped partly in a single run; the variation between runs is large (with default settings heavy reached
between 1/6 and 4/6), so this is not certain. Two things remained at this point: the AMCL settings (Task 2) and
heavy's odometry (Task 1, robot stage); see [ROBOTLAR.md](ROBOTLAR.md) §4–5 for the outcome. CSVs:
[results/2026-12-17_gorev1_bati_genisletme_kosu5_nav_metrics.csv](results/2026-12-17_gorev1_bati_genisletme_kosu5_nav_metrics.csv),
[results/2026-12-17_gorev1_amcl_deneme_kosu6_nav_metrics.csv](results/2026-12-17_gorev1_amcl_deneme_kosu6_nav_metrics.csv).

### 6.7 Invented street furniture and the second narrow passage (2026-12-18)

Team decision: from now on the world does not have to match the South Campus exactly; for the presentation and the
video the square should be livelier and the missing narrow passage should be completed. The following objects,
which are not on the map, were added:

| What | Count | Where and how |
|---|---|---|
| Lamp post | 66 | along roads and pavements, ~20 m apart, alternating sides, arm facing the road; 4.5 m |
| Bench | 40 | along the paths, ~16 m apart, facing the path; concrete base, wooden seat and back |
| Litter bin | 20 | at the end of every second bench |
| Tree (lawn) | 55 | on the lawns, at least 5 m apart; three crown shapes (round, cypress, double crown). The 29 trees from the map stay in place |
| Fenced narrow passage | 1 gate | a 1.2 m fence straight across the 3.5 m corridor between the long stairs west of the library and 1. Erkek Yurdu, with a gate in the middle: **1.80 m**, both robots pass (0.84 m and agile only until 2026-12-20) |

![Square, west road and the fenced narrow passage](img/dunya_sokak_esyalari.jpg)

**How they are placed.** `tools/street_furniture.py`, with settings in `data/campus_design.yaml` →
`furniture` (seeded, deterministic). After `build_layout.py` has placed everything from the map, it places the
furniture and writes it to `campus_layout.yaml`: lamps and bins as `lamp_*`, `bin_*`
wall rows, benches in `benches`, trees in `trees`. The Gazebo world, Task 2's plan map and
the tests therefore see the furniture without any other change. Rules:

- nothing is placed on roads or paths (lamps may stand at the pavement edge);
- nothing within 3 m of a stop, loading bay or start point, within 1.2 m of the pedestrian routes,
  within 1 m of the closable zones (Task 3 `closures.yaml`) or within 4.5 m of the fenced gate;
- every object either leans against an obstacle (gap ≤ 0.3 m) or stands at least 1.6 m away from all
  obstacles. So **no new narrow gap is created**: there is no gap that a robot could enter and get stuck in
  (the 32 old gaps from the map are still there).

**The LiDARs see them.** All objects cross both scan planes: the concrete base of a bench crosses agile's 0.29 m
plane, its back and armrests cross heavy's 0.51 m plane; lamps, bins and the fence
start at the ground. The collision shapes are the same boxes as in the plan map.

**The corridor gate was widened to 1.80 m (2026-12-20).** In both of Task 2's presentation runs with pedestrians,
agile got stuck at this gate and missed the delivery (its position was correct, error 0.11–0.15 m). By team
decision the gate was opened to both robots. The width was chosen in simulation; driving back and forth between
(44.5, −12.0) and (50.6, −17.2), saved map + AMCL, no pedestrians:

| Gate | agile | heavy |
|---|---|---|
| 0.84 m (old) | 2/4 (2026-12-18) | does not fit |
| 1.30 m | 4/4 | **1/3**: "collision ahead" at the gate |
| **1.80 m** | **4/4** | **4/4** |

At 1.30 m heavy has 0.2 m on each side, the same margin with which agile got stuck at 0.84 m.
At 1.80 m it has 0.46 m on each side. The price: only one path is left that agile alone can use
(the cafe garden). The mapping tour did not change. The next paragraphs and the table describe the
0.84 m gate.

**Second narrow passage (until 2026-12-20).** The plan asked for "at least 2 short paths where only agile fits", and
the cafe gate was the only one. The straight 3.5 m corridor between the long stairs and 1. Erkek Yurdu was
closed with a fence like the one of the cafe garden, with a 0.84 m gate in the middle. agile's footprint was then
0.49 m (0.175 m margin per side); heavy's planner treats the robot as a circle with a radius of 0.435 m, half of
the opening (0.42 m) is smaller than that, so heavy cannot plan through it and uses the corridor on the library
side of the stairs. The same query on the saved map, (44.5, −12.0) → (50.6, −17.2), 8.0 m in a straight line:
agile found a path of **8.1 m** through the gate, heavy **51.1 m** around the stairs. `build_layout.py`
still checks that both robots reach every stop (the cafe garden only agile).

First a row of posts between the ends of two stairs was tried (gap 0.80, then 0.84 m), but the row
stood at ~46° to the path: agile saw not 0.84 m in front of it but a slanted slot of roughly 0.3 m, and got
stuck in 5 of 6 crossings. That is why the gate was moved to the corridor, perpendicular to the path.

**The narrow gates were passed about half of the time (2026-12-18).** With the saved map (AMCL), agile drove back
and forth 3 times through each of the two gates:

| Gate | Tried to cross the gate | Passed | Got stuck or found no path |
|---|---|---|---|
| Corridor gate, 0.84 m | 4 | 2 | 2 (in the next 2 attempts it drove around and arrived) |
| Cafe garden gate, 0.80 m | 4 | 2 | 2 |

When stuck, agile stands at the gate and Nav2's controller (RPP) keeps reporting "collision
ahead". Reason: AMCL's lateral error (0.15–0.2 m) is as large as the margin at the gate
(0.155–0.175 m). Even if the route passes through the middle of the gate on the map, it is shifted to one
side relative to the robot's true position. Once the robot is stuck, the LiDAR marks the gate as blocked and
the plan goes around. In reality a 0.43 m Jackal passes 0.80 m easily; the limits are the position accuracy in
simulation and the controller. A wider gate also lets heavy in (heavy's planner passes when half of the opening
exceeds 0.435 m). The solutions were left to Task 2 (position accuracy) and Task 3 (straight approach and slow
driving at the gate, see [navigation.md](interfaces/navigation.md) §3 and §9b).

**Files of the other tasks.** Task 2's plan map and mapping tour were regenerated (heavy sees
84.4% of the surfaces, agile 75.9%, with 60 points each). Pedestrian routes and closable
zones did not change; `test_pedestrians.py` now checks the benches too. The furniture is kept away from the
pedestrian routes and zones, so if those change, the world must be regenerated (§7).

### 6.8 Locations of the "3 tours" presentation scenario (2026-12-20)

Team decision: the deliveries should be close together, so that a short presentation can show three tours. In each
tour the large robot takes 1 heavy (25 kg) and 2 light (5 kg) parcels from the station and delivers the heavy one
itself; the small robot meets it at that stop, takes the light parcels and delivers them; the large robot returns
to the station.

| Tour | heavy | agile |
|---|---|---|
| 1 | `dining_hall` (1. Erkek Yurdu) | `square` → `square_north` |
| 2 | `student_center` | `parking_lot` → `library_back` |
| 3 | `library` | `cafe_front` → `garden_cafe` (agile only) |

Six locations were added for this (the places are on the map, the names are ours):

| Key | Place | Pose |
|---|---|---|
| `station` | in front of 1. Erkek Yurdu, loading station; two robots side by side with `bays` | (37.5, −15.0) |
| `square` | middle of the South Square | (10.0, −2.0) |
| `square_north` | north of the South Square | (12.0, 28.0) |
| `parking_lot` | open area east of Social Hall | (72.0, 40.0) |
| `library_back` | east side of Washburn Hall | (85.5, 2.0) |
| `cafe_front` | in front of COFFEE 1863 | (60.5, −18.5) |

All of them have `demo: true`: Task 4's random delivery mode does not use these places, so older seeded
runs stay the same. Only the location markers changed in the world; obstacles, furniture and plan map are the same.

**Starting the robots next to the station.** For heavy, the depot is 157 m (~5 minutes) from the station:

```bash
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station
```

The poses are under `robots.<robot>.starts.station`. The default (`start:=spawn`) is still the depot. SLAM and
the mapping tour always start at the depot; `start:=station` works only with the saved map, otherwise the launch
stops with an error message.

**Full rehearsal (2026-12-20, simulation).** Task 4's part was not ready yet, so a temporary script (not in the
repository) ran the tours. Saved map + AMCL, 14 pedestrians, `start:=station`: **9 of 9 deliveries completed,
17:03** (simulation time; 37 minutes of wall time because the RTF was ~0.5).

| Tour | Meeting | heavy's waiting time | End of tour |
|---|---|---|---|
| 1 | 3:25 | 118 s | 6:19 |
| 2 | 9:24 | 93 s | 11:57 |
| 3 | 14:03 | 10 s (agile waited 29 s) | 17:03 |

AMCL position error: heavy RMSE 0.24 m (max 0.99 m), agile 0.27 m (max 0.93 m); agile 0.19 m in the cafe
garden. Pedestrian contacts: 5 (`nav_metrics`). Three of them were on the route `ped_6` had in that run; the route
was moved afterwards (below).

**Pedestrians.** In the first rehearsal heavy and `ped_10`, a pedestrian looking at a phone, blocked each other on
the library road (the run was stopped after 12 minutes). The cause was in `pedestrian_walker.cc`: a pedestrian
touching a robot turns around after 8 s, but the step away from the robot was also counted as "entering the robot"
and blocked. The step away is now allowed. `ped_6` and `ped_10` now cross the robots' road instead of walking along
it. With the final route of `ped_6` only tour 1 was repeated: 0 contacts, 0 recoveries, meeting at 1:55; the three
tours were not run again from the start.

Logs: [results/2026-12-20_gorev1_3tur_prova_loglari.zip](results/2026-12-20_gorev1_3tur_prova_loglari.zip)
(`localization_error` CSVs, timeline, `nav_metrics`, summary).

## 7. Regenerating

```bash
cd src/campus_delivery_gazebo
python3 tools/osm_fetch.py --force       # download the OSM data again (needs internet)
python3 tools/georef_orienteering.py     # fit the map to OSM (~30 s)
python3 tools/campus_plan.py             # image, CSV and the tables in this document
python3 tools/build_layout.py            # config/campus_layout.yaml + data/ground/classes.png
                                         # (--preview x.png: check image)
python3 tools/ground_texture.py          # worlds/textures/south_campus_ground.jpg
python3 scripts/generate_world.py        # worlds/south_campus.sdf
```

When the world changes, Task 2's files are regenerated too (`src/campus_delivery_slam`):

```bash
ros2 run campus_delivery_slam map_quality --export-plan maps/campus --plan-resolution 0.1
ros2 run campus_delivery_slam make_tour -o config/mapping_tour.yaml --max-points 60
```

To change a location, the depot, a start point, the winding road, the cafe garden, the passage with posts or the
street furniture (`furniture`), edit `data/campus_design.yaml` and run the last three commands.
The furniture is placed again inside `build_layout.py`; if the pedestrian routes or the closable zones
(Task 3) change, regenerating is also needed because the furniture is kept away from them. The outputs
are deterministic (same input, same files).

Requirements: `python3-opencv`, `python3-numpy`, `python3-pil`, `python3-yaml`, `ghostscript`,
`fonts-dejavu-core`. These tools are not used at run time and are not installed with the package.
