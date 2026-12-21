# Interface Contract (INTERFACES)

This document is the **fixed** contract that lets four people work in parallel. To change a name or type here,
open a PR for this file first, get the team's approval, then change the code.
Task details: [Navigation (Task 3)](interfaces/navigation.md)

Tasks: 1 = world and robots, 2 = SLAM, localization and map merging, 3 = navigation and obstacle avoidance,
4 = task assignment and route optimization.

## 1. Robots and namespaces

| Robot | Namespace | Body (L×W) | Circumscribed radius | Capacity | Max speed | LiDAR |
|-------|-----------|------------|----------------------|----------|-----------|-------|
| Heavy (Panther body, 4 wheels, skid steer) | `/heavy` | 0.81 × 0.85 m | 0.63 m | 50 kg | 0.8 m/s (Nav2: 0.7) | 20 m, 720 rays, 10 Hz |
| Agile (Jackal body, 4 wheels, skid steer) | `/agile` | 0.51 × 0.43 m | 0.35 m | 8 kg | 1.2 m/s (Nav2: 1.0) | 12 m, 360 rays, 10 Hz |

The robot list is always used in the order `["heavy", "agile"]`. A new robot is a new namespace;
the code does not change (only `campus_layout.yaml`, `robots.yaml`, `fleet.yaml`, `bridge_<ns>.yaml`).

## 2. TF tree (single, shared `/tf`)

All robots publish to the **same** `/tf` and `/tf_static` topics; frame names are prefixed with `<ns>/`.
SLAM mode (default):

```
map                                   (merged map frame, /map)
├── heavy/map      [static, slam.launch.py: spawn pose]
│   └── heavy/odom          [slam_toolbox]
│       └── heavy/base_footprint   [EKF: robot_localization (wheel speed + IMU gyro)]
│           └── heavy/base_link    [robot_state_publisher, frame_prefix="heavy/"]
│               ├── heavy/lidar_link, heavy/imu_link, ...
│               └── heavy/{front,rear}_{left,right}_wheel
└── agile/map      [static]
    └── agile/odom → agile/base_footprint → agile/base_link
                                             ├── agile/lidar_link, agile/imu_link, ...
                                             └── agile/{front,rear}_{left,right}_wheel
```

With a saved map (`localization:=true`), AMCL publishes `map → <ns>/odom` directly.

Rules
- `map → <ns>/map` = the robot's `robots.<ns>.spawn` pose in `campus_layout.yaml` (known start pose assumption).
- `<ns>/odom → <ns>/base_footprint` is published by a **single** source: the EKF in bringup (`odometry.launch.py`).
  If `sim.launch.py` is started alone (`odom_tf:=true`, default), Gazebo DiffDrive publishes it
  (`bridge_<ns>_odom_tf.yaml`); bringup turns this off with `odom_tf:=false`.
- `header.frame_id` of the sensor messages: `<ns>/lidar_link`, `<ns>/imu_link`; odometry `<ns>/odom` → `<ns>/base_footprint`.

## 3. Topics

| Topic | Type | Publisher | Subscriber | Note |
|-------|------|-----------|------------|------|
| `/clock` | rosgraph_msgs/Clock | bridge | everyone | `use_sim_time: true` in every node |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | bridge, RSP, slam, static | everyone | §2 |
| `/<ns>/scan` | sensor_msgs/LaserScan | bridge (gpu_lidar) | robot_scan_filter, costmaps | QoS: sensor data |
| `/<ns>/imu` | sensor_msgs/Imu | bridge | (EKF) | 100 Hz |
| `/<ns>/odom` | nav_msgs/Odometry | bridge (DiffDrive) | EKF | raw wheel odometry, 30 Hz |
| `/<ns>/odometry/filtered` | nav_msgs/Odometry | EKF | Nav2 (`odom_topic`) | wheel speed + IMU gyro |
| `/<ns>/scan_filtered` | sensor_msgs/LaserScan | robot_scan_filter | slam_toolbox | scan with the other robots removed |
| `/<ns>/joint_states` | sensor_msgs/JointState | bridge | RSP | wheel encoders |
| `/<ns>/robot_description` | std_msgs/String | RSP | spawn, RViz | transient local |
| `/<ns>/cmd_vel` | geometry_msgs/Twist | collision_monitor (or teleop) | bridge → Gazebo | **Twist** (not Stamped) |
| `/<ns>/cmd_vel_nav` | geometry_msgs/Twist | controller_server, behavior_server | traffic_manager (`traffic:=false` → velocity_smoother) | start of the velocity chain |
| `/<ns>/cmd_vel_gated` | geometry_msgs/Twist | traffic_manager | velocity_smoother | zero while yielding ([navigation.md](interfaces/navigation.md)) |
| `/<ns>/robots_scan` | sensor_msgs/LaserScan | robot_obstacle_scan | costmap `robots_layer` | bodies of the other robots (virtual scan from TF) |
| `/<ns>/yielding` | std_msgs/Bool | traffic_manager | Task 4 executor, metrics | `true` = yielding to the other robot |
| `/<ns>/cmd_vel_smoothed` | geometry_msgs/Twist | velocity_smoother | collision_monitor | `collision_monitor:=false` → the smoother writes `cmd_vel` directly |
| `/<ns>/plan_execution` | std_msgs/String (JSON) | plan_executor (Task 3) | Task 4, metrics | progress of the multi-stop plan |
| `/fleet/closed_paths` | std_msgs/String | closure_manager (Task 3) | Task 4 | ids of closed paths, comma separated, transient local |
| `/fleet/speed_zones` | std_msgs/String | scenario script, manual | speed_zone_manager (Task 3) | `enable:<id>` / `disable:<id>` a slow zone |
| `/<ns>/speed_limit` | nav2_msgs/SpeedLimit | global costmap SpeedFilter | controller_server | percentage of max speed in a slow zone |
| `/fleet/nav_metrics` | std_msgs/String (JSON) | nav_metrics (Task 3) | report | one row per goal, same as the CSV |
| `/pedestrians/poses` | geometry_msgs/PoseArray | Task 1 walking people (`pedestrian_walker`) / pedestrian_sim (`actors:=false`) | nav_metrics, closure_manager, campus_markers | pedestrian positions, `map` |
| `/campus/markers` | visualization_msgs/MarkerArray | campus_markers (Task 1, `sim.launch.py`) | RViz | stops and building names, loading bays, narrow passages, closable zones; `map`, transient local, once |
| `/campus/live_markers` | visualization_msgs/MarkerArray | campus_markers | RViz | robot labels (model, state, parcels on board, next stop; from `/fleet/robot_status` and `/<ns>/plan_execution`) and pedestrians; 4 Hz |
| `/campus/plan_markers` | visualization_msgs/MarkerArray | campus_markers | RViz | each robot's last plan (`/fleet/plans`) as a numbered route; transient local |
| `/<ns>/map` | nav_msgs/OccupancyGrid | slam_toolbox | map_merger | frame `<ns>/map`, transient local |
| `/map` | nav_msgs/OccupancyGrid | map_merger | Nav2 global costmaps, RViz | frame `map`, 0.05 m, transient local, 1 Hz |
| `/<ns>/ground_truth/odom` | nav_msgs/Odometry | Gazebo OdometryPublisher → `ground_truth.launch.py` bridge | localization_error | **evaluation only**: true pose, frame `map`, child `<ns>/base_footprint`, 30 Hz |
| `/<ns>/localization_error` | geometry_msgs/Vector3Stamped | localization_error | RViz/rqt, report | x = forward, y = lateral [m] (true robot frame), z = heading error [rad]; 10 Hz |
| `/<ns>/localization_error/xy` | std_msgs/Float64 | localization_error | rqt_plot | position error [m] |
| `/<ns>/plan` | nav_msgs/Path | planner_server | RViz, fleet | |
| `/<ns>/goal_pose` | geometry_msgs/PoseStamped | RViz | bt_navigator | manual goal |
| `/<ns>/local_costmap/costmap`, `/<ns>/global_costmap/costmap` | nav_msgs/OccupancyGrid | Nav2 | RViz | |
| `/fleet/robot_status` | campus_delivery_interfaces/RobotStatus | plan_executor (Task 3; or Task 4's own executor if it writes one) | fleet_manager, other robot | 2 Hz, one message per robot |
| `/fleet/plans` | campus_delivery_interfaces/DeliveryPlan | fleet_manager | executors, RViz | |
| `/fleet/depot_mission` | std_msgs/String (JSON) | mobile_depot_manager (Task 4) | report, RViz | moving-depot mission: tours, ETAs, delivered/missed; transient local |
| `/fleet/blocked_paths` | std_msgs/String | scenario script (Task 1), manual | closure_manager, fleet_manager | `close:<id>` / `open:<id>`; ids in `campus_delivery_navigation/config/closures.yaml` |

## 4. Services and actions

| Name | Type | Server | Use |
|------|------|--------|-----|
| `/<ns>/navigate_to_pose` | nav2_msgs/action/NavigateToPose | bt_navigator | single goal |
| `/<ns>/navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | bt_navigator | multi-stop (no waiting at stops) |
| `/<ns>/follow_waypoints` | nav2_msgs/action/FollowWaypoints | waypoint_follower | multi-stop + waiting at stops (2 s) |
| `/<ns>/compute_path_to_pose` | nav2_msgs/action/ComputePathToPose | planner_server | **cost matrix** (Task 4), `planner_id: "GridBased"` |
| `/<ns>/slam_toolbox/save_map` | slam_toolbox/srv/SaveMap | slam_toolbox | saving the map (Task 2) |
| `/<ns>/slam_toolbox/serialize_map` | slam_toolbox/srv/SerializePoseGraph | slam_toolbox | for localization mode |
| `/fleet/submit_requests` | campus_delivery_interfaces/srv/SubmitCargoRequests | fleet_manager | send cargo requests, receive plans |

Message definitions: `src/campus_delivery_interfaces/{msg,srv}`: `CargoRequest`, `RobotStatus`, `PlanStop`, `DeliveryPlan`, `SubmitCargoRequests`.

## 5. Location file (single source of truth)

`src/campus_delivery_gazebo/config/campus_layout.yaml`

```yaml
boundary:  {x_min, x_max, y_min, y_max, height}      # campus boundary (also defines the map_merger grid)
buildings: {name: [cx, cy, sx, sy, h, yaw]}          # yaw (6th value) is optional, default 0
walls:     {name: [x1, y1, x2, y2, thickness, h]}    # hedge_*: hedge, steps_*: stairs
trees:     [[x, y], ...]
benches:   [[x, y, yaw], ...]
locations: {name: {pose: [x, y, yaw], building: str, narrow_only: bool, demo: bool,
                   bays: {robot: [x, y, yaw]}}}        # delivery/pickup points (in the map frame)
robots:    {heavy: {spawn: [x, y, yaw], starts: {station: [x, y, yaw]}}, agile: {...}}
```

- This file is generated too: `tools/build_layout.py` (OSM + orienteering map +
  `data/campus_design.yaml`, see [KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6). Locations, depot and start
  poses are changed in `campus_design.yaml`.
- The world is generated from this file: `python3 src/campus_delivery_gazebo/scripts/generate_world.py`
  (the generated `worlds/south_campus.sdf` is not edited by hand).
- The `locations` names are used in `CargoRequest.pickup_location/dropoff_location`.
- `narrow_only: true` → only the robot that fits through a narrow passage (agile) can go there. A robot for
  which Nav2 finds no plan is not suitable either.
- `demo: true` → a stop of the "3 tours" scenario ([KAMPUS_PLANI.md](KAMPUS_PLANI.md) §6.8); Task 4's
  random deliveries (`delivery_candidates`) do not use it.
- `starts` → other start poses, selected with `bringup.launch.py localization:=true start:=<name>`.
- Coordinates are in the `map` frame, in metres; origin = centre of the square.

## 6. Parameter files

| File | Owner | Contents |
|------|-------|----------|
| `campus_delivery_gazebo/config/bridge_<ns>.yaml` | Task 1 | Gazebo ↔ ROS topic mapping |
| `campus_delivery_slam/config/slam_toolbox.yaml` | Task 2 | shared SLAM parameters (frames are filled in by the launch file) |
| `campus_delivery_navigation/config/nav2_template.yaml` | Task 3 | the **single** Nav2 template; `${ns}`, `${robot_radius}`, … |
| `campus_delivery_navigation/config/robots.yaml` | Task 3 | radius, speed, acceleration, inflation per robot |
| `campus_delivery_tasks/config/fleet.yaml` | Task 4 | capacity, speed, start location, cost weights |

## 7. Python function boundaries (Task 4 ↔ others)

`campus_delivery_tasks.planning` (independent of ROS, unit tested):

```python
Location(name, x, y, yaw=0.0, narrow_only=False)
RobotSpec(robot_id, capacity_kg, speed_mps, fits_narrow, start_location)
Request(request_id, weight_kg, pickup, dropoff, priority=1)          # priority 1..5
Stop(location, action, request_id)                                    # action: "pickup" | "dropoff"
Plan(robot_id, stops, distance_m, duration_s)

load_locations(layout: dict) -> dict[str, Location]
DistanceFn = Callable[[str, str], float]                              # location name -> metres
euclidean(locations) -> DistanceFn
Planner(robots, locations, distance: DistanceFn | None, config: PlannerConfig | None)
Planner.plan(requests) -> (dict[robot_id, Plan], list[rejected_request_id])
```

Contract: if a **per-robot distance** is needed (heavy and agile can use different paths), Task 4
extends `DistanceFn` to `Callable[[robot_id, str, str], float]`; the Nav2-based implementation
returns the path length of the `/<ns>/compute_path_to_pose` result, or `math.inf` if there is no plan.

`campus_delivery_tasks.mobile_depot` (independent of ROS): the **moving depot** mode. The depot (heavy)
goes from stop to stop on a schedule; the carrier (agile) takes at most `capacity` parcels and
reloads wherever the depot is parked at that time:

```python
DepotStop(location, arrive_s, depart_s=inf)          # the depot is there during [arrive_s, depart_s]
Delivery(delivery_id, location, parcels=1)
CarrierConfig(capacity, speed_mps, start_location, start_time_s=0, load_time_s=30,
              unload_time_s=10, return_to_depot=False, time_limit_s=2.0)
MobileDepotPlanner(schedule, carrier, distance: DistanceFn, locations).plan(deliveries)
    -> DepotPlan(tours: [Tour(depot_stop, depot_location, arrive_s, load_start_s, depart_s,
                              deliveries, delivery_times_s, end_s, distance_m)],
                 rejected, finish_s, distance_m)
matrix_distance({a: {b: m}}, fallback) -> DistanceFn  # Nav2 path length matrix (distance_matrix node)
```

Mission file: `campus_delivery_tasks/config/mobile_depot.yaml` (`depot_schedule`, `deliveries`, `carrier`).

`campus_delivery_slam.grid_merge` (independent of ROS):

```python
GridSpec(resolution, width, height, origin_x, origin_y, origin_yaw=0.0)
SourceMap(spec, data: np.ndarray[int8] (H, W), pose_in_global: (x, y, yaw))
GridMerger(target: GridSpec).merge(list[SourceMap | None]) -> np.ndarray[int8] (H, W)
```

`campus_delivery_slam.pose_error` (independent of ROS):

```python
pose_error(est: (x, y, yaw), true: (x, y, yaw)) -> PoseError(dx, dy, along, cross, xy, yaw)
wrap_angle(a) -> [-pi, pi)      ErrorStats().add(e); .mean .rmse .max
```

`campus_delivery_slam.map_metrics` (independent of ROS, map accuracy):

```python
load_map(yaml_path, offset=(0, 0), pad=1.0) -> (grid int8 [-1/0/100], GridInfo)   # map_server .yaml/.pgm
reference_outline(layout: dict, info: GridInfo) -> bool (H, W)    # outline of the campus_layout.yaml obstacles
compare(grid, ref_outline, res, tol=0.15, region=None) -> MapScore(iou, precision, recall, coverage, mean_dist, ...)
```

## 8. Launch entry points

| Command | What it starts |
|---------|----------------|
| `ros2 launch campus_delivery_bringup bringup.launch.py [gui:=false] [rviz:=false] [nav:=false] [fleet:=false]` | everything |
| `ros2 launch campus_delivery_gazebo sim.launch.py [gui:=false]` | Gazebo + 2 robots + bridges |
| `ros2 launch campus_delivery_slam odometry.launch.py [robots:=heavy,agile]` | EKF ×N |
| `ros2 launch campus_delivery_slam slam.launch.py [robots:=heavy,agile] [slam_params:=<yaml>]` | robot_scan_filter + slam_toolbox ×N + map_merger; `slam_params`: parameter overrides under `all:` / `<ns>:` (can also be given to bringup) |
| `ros2 launch campus_delivery_slam ground_truth.launch.py [log_dir:=~/campus_delivery_logs] [error:=true]` | evaluation: true pose bridge + localization_error (CSV) |
| `ros2 run campus_delivery_slam mapping_tour [--ros-args -p robots:="['agile']"]` | mapping tour of `config/mapping_tour.yaml` through Nav2 `/<ns>/follow_waypoints` |
| `bash src/campus_delivery_slam/scripts/save_maps.sh [folder]` | `/map` + `/<ns>/map` (.pgm/.yaml) + pose graphs (`serialize_map`) |
| `ros2 run campus_delivery_slam map_quality <folder\|yaml> [--tol 0.15] [--png <folder>]` | compares a map with the `campus_layout.yaml` reference (IoU) |
| `ros2 launch campus_delivery_navigation navigation.launch.py [robots:=heavy,agile]` | Nav2 ×N |
| `ros2 run campus_delivery_tasks fleet_manager` / `demo_requests` | assignment service / sample requests |
| `ros2 launch campus_delivery_tasks mobile_depot.launch.py [mission_file:=...] [distance_matrix_file:=...]` | moving-depot mission (heavy = depot, agile = carrier; needs plan_executor) |
| `ros2 run campus_delivery_tasks plan_depot [mission.yaml] [--matrix m.yaml] [--capacity Y]` | computes and prints the same plan without ROS |
| `ros2 run campus_delivery_tasks distance_matrix --ros-args -p robot:=agile -p use_sim_time:=true` | matrix of path lengths between locations from Nav2 (YAML) |

## 9. Common rules

- Every node uses `use_sim_time: true`.
- Absolute topic names (`/heavy/scan`) in parameter files, relative names (`cmd_vel_nav`) only inside a namespace.
- The type of `cmd_vel` is `geometry_msgs/Twist` (Jazzy default). If it changes, the bridge and Nav2 change together.
- Units: metre, second, radian, kilogram.
