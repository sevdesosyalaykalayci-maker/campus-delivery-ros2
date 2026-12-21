# Task 3 interface contract: Navigation (Nav2 + obstacle avoidance)

Owner: Task 3 (`campus_delivery_navigation`). General contract: [INTERFACES.md](../INTERFACES.md).
This file says what navigation **expects from the other tasks** and what it **gives to them**.
To change a name, type or format here, open a PR for this file first and tag the task concerned.

## 1. Inputs expected by Task 3

| Input | Type / format | From | Rule |
|-------|---------------|------|------|
| `/clock` | rosgraph_msgs/Clock | Task 1 (bridge) | all nodes `use_sim_time: true` |
| `/tf`, `/tf_static` | single global tree | Task 1/2 | `map → <ns>/map → <ns>/odom → <ns>/base_footprint` must be resolvable at any time |
| `<ns>/odom → <ns>/base_footprint` | TF, ≥ 20 Hz | Task 2 (EKF) | a **single** publisher; `global_frame` of the local costmap |
| `map → <ns>/base_footprint` | TF chain | Task 2 | used by the global costmap, `robot_obstacle_scan` and `traffic_manager`. Two modes: **SLAM** (default) `map → <ns>/map` (static, spawn) `→ <ns>/odom` (slam_toolbox); **saved map** (`localization:=true`) `map → <ns>/odom` directly from AMCL (the static `map → <ns>/map` TF is still published, for `robot_scan_filter`). Navigation works the same in both modes, it only looks at the chain `map → … → base_footprint` |
| `/map` | nav_msgs/OccupancyGrid | Task 2 (`map_merger` or `map_server`) | frame `map`, 0.05 m from SLAM and 0.10 m for the saved map, **transient local**, values −1/0/100. The other robots must **not** be in the map (`robot_scan_filter`) |
| `/<ns>/scan` | sensor_msgs/LaserScan | Task 1 | frame `<ns>/lidar_link`, sensor-data QoS, raw (unfiltered) scan: this is where the costmaps see pedestrians and the other robot |
| `/<ns>/odometry/filtered` | nav_msgs/Odometry | Task 2 | Nav2 `odom_topic` |
| `/<ns>/cmd_vel` (subscriber) | geometry_msgs/**Twist** | Task 1 (bridge) | not Stamped |
| `campus_layout.yaml` → `locations` | `{name: {pose: [x, y, yaw]}}` | Task 1 | in the `map` frame, metres/radians; stop names are resolved here |
| `robots.yaml` | see §4 | Task 3 | **single source of truth** for robot size and speed |

If an input is missing:
- Without `map → <ns>/base_footprint`, that robot is not drawn into the others' `robots_layer` and takes no part in the traffic rule.
- Until `/map` arrives, the global costmap waits (`allow_unknown: true`, plans through unknown space are allowed).

## 2. Outputs of Task 3

### Actions (per robot, `/<ns>/…`)

| Action | Type | Used by | Note |
|--------|------|---------|------|
| `navigate_to_pose` | nav2_msgs/action/NavigateToPose | Task 4 executor, RViz | single goal |
| `navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | Task 4 | no waiting at stops |
| `follow_waypoints` | nav2_msgs/action/FollowWaypoints | plan_executor (multi-stop route) | waits 2 s at each stop, `stop_on_failure: true`: it stops at the first failed stop, which is `missed_waypoints[0]`; plan_executor retries 3 times after 3 s, then skips it |
| `compute_path_to_pose` | nav2_msgs/action/ComputePathToPose | Task 4 (distance matrix) | `planner_id: "GridBased"`; from the robot's position if `use_start: false`; no plan → error code → `math.inf` |

Goal poses are **always** sent with `header.frame_id: "map"`.

### Topics

| Topic | Type | Note |
|-------|------|------|
| `/<ns>/plan` | nav_msgs/Path (`map`) | **every** path the planner produces (including Task 4's distance queries) |
| `/<ns>/received_global_plan` | nav_msgs/Path (`<ns>/base_footprint`) | the part of the path the controller (RPP) is following **right now** inside the local costmap, in the robot frame; "the robot is driving" is taken from here |
| `/<ns>/robots_scan` | sensor_msgs/LaserScan (`<ns>/base_footprint`, 720 rays, 8 m) | bodies of the other robots, a virtual scan made from TF; only for the costmap `robots_layer` |
| `/<ns>/yielding` | std_msgs/Bool | `true` = the robot is yielding (waiting). On change + 2 Hz. Task 4 can set the state to `RobotStatus.BLOCKED`; usable as a "waiting time" metric |
| `/<ns>/local_costmap/costmap`, `/<ns>/global_costmap/costmap` | nav_msgs/OccupancyGrid | RViz |
| `/fleet/closed_paths` | std_msgs/String (transient local) | ids of the currently closed paths, `"square_center,garden_gate"` |
| `/keepout_filter_mask`, `/costmap_filter_info` | OccupancyGrid / CostmapFilterInfo | closure_manager → global costmap KeepoutFilter |
| `/speed_filter_mask`, `/speed_filter_info` | OccupancyGrid / CostmapFilterInfo | speed_zone_manager → global costmap SpeedFilter (cell = % of max speed, 0 = no limit) |
| `/<ns>/speed_limit` | nav2_msgs/SpeedLimit | SpeedFilter → controller_server; percentage while the robot is in a slow zone |
| `/fleet/active_speed_zones` | std_msgs/String (transient local) | currently active slow zones |
| `/fleet/robot_status` | campus_delivery_interfaces/RobotStatus | plan_executor, 2 Hz per robot (load fields 0: the plan message has no weight) |
| `/<ns>/plan_execution` | std_msgs/String (JSON) | plan_executor: `{"plan","state","current_stop","stops","missed_stops","elapsed_s"}` |
| `/fleet/nav_metrics` | std_msgs/String (JSON) | nav_metrics: one row per goal (§10) |
| `/pedestrians/poses` | geometry_msgs/PoseArray (`map`) | Task 1's walking people; `pedestrian_sim` publishes the same with `actors:=false` |

### Input topics (published by others, read by Task 3)

| Topic | Type | From | Format |
|-------|------|------|--------|
| `/fleet/plans` | DeliveryPlan | Task 4 fleet_manager | §3 |
| `/fleet/speed_zones` | std_msgs/String | scenario script, manual | `"enable:<id>"`, `"disable:<id>"`; ids in `config/speed_zones.yaml` |
| `/fleet/blocked_paths` | std_msgs/String | Task 1 scenario script, manual | `"close:<id>"`, `"open:<id>"`, just `"<id>"` = close; ids in `config/closures.yaml` |

### Velocity chain

```
controller_server / behavior_server → /<ns>/cmd_vel_nav
    → traffic_manager (zero while yielding) → /<ns>/cmd_vel_gated
    → velocity_smoother → /<ns>/cmd_vel_smoothed
    → collision_monitor (slows down/stops collision_time before contact) → /<ns>/cmd_vel → Gazebo
```
`traffic:=false` → the smoother listens to `cmd_vel_nav` directly; `collision_monitor:=false` → the smoother writes `cmd_vel` directly.

## 3. Multi-stop route: Task 4 → Task 3

Task 4 produces a `campus_delivery_interfaces/DeliveryPlan` (`robot_id`, ordered `PlanStop[]`) for a robot.
It is turned into Nav2 goals like this:

1. Every `PlanStop.location` name is resolved to `[x, y, yaw]` with `campus_layout.yaml` `locations[name].pose`.
2. Consecutive stops at the **same location** become one waypoint (e.g. two pickups at the same place).
   Narrow gates are crossed in a straight line (since 2026-12-18): for each crossing **two gate poses** are added
   on the gate axis, 1.5 m before and 1.5 m behind the gate, both facing the driving direction. This happens when
   entering and leaving a stop behind the gate (`narrow_only`, e.g. `garden_cafe`; since 2026-12-19 also for the
   last stop, and if a plan arrives while the robot is behind the gate, the exit is driven first), and on every
   leg whose straight line cuts a gate's fence, if the robot fits through the gate. Gates are found from
   `campus_layout.yaml` `walls` (`gates.py`). These poses are not stops: `current_stop` shows the next real stop,
   they never appear in `missed_stops`, and they are skipped after 1 retry.
   If the last stop is behind the gate, the plan ends when the robot is outside again (in simulation `succeeded`
   comes about 90 s after the delivery); if only the exit fails, the plan is still `succeeded`.
   To turn this off: `plan_executor` parameter `gate_approach:=false`.
3. `poses: PoseStamped[]` (`frame_id: map`) are sent to the `/<robot_id>/follow_waypoints` action.
4. Feedback `current_waypoint` = index of the current stop; `missed_waypoints` in the result (Jazzy: `WaypointStatus[]`, with error code) are the skipped stops → Task 4 reassigns them.
5. The loading/unloading time at a stop is `waypoint_pause_duration: 2000` ms (Nav2 parameter); for different times, the executor uses a separate `navigate_to_pose` per waypoint.

`plan_executor` (Task 3) does this: it listens to `/fleet/plans`, a new plan for a robot cancels the old one, and
an empty plan only cancels. Progress is in `/<ns>/plan_execution` and `/fleet/robot_status`.

**Task 4's moving-depot mode relies on `plan_executor`** (it does NOT work with `executor:=false`): the delivery
tours of the carrier (agile) run through `/fleet/plans` → `plan_executor`, while the depot (heavy) is driven by
`mobile_depot_manager` directly through `/heavy/navigate_to_pose`. The two outputs below are therefore a **fixed
contract**; to change them, open a PR for this file first and tag Task 4.

`/<ns>/plan_execution` (std_msgs/String, JSON, on every change):

| Field | Type | Meaning |
|-------|------|---------|
| `plan` | int | the executor's plan counter (1, 2, …) |
| `state` | `"running"` \| `"succeeded"` \| `"failed"` \| `"canceled"` | `failed` = at least one stop was skipped or the action was rejected |
| `current_stop` | int \| null | index of the current stop in the plan; `null` unless `running` |
| `stops` | string[] | the plan's stops **exactly** as `"P:<request_id>@<location>"` / `"D:<request_id>@<location>"` (PICKUP = P, any other action D) |
| `missed_stops` | int[] | indices of stops skipped after 3 tries |
| `elapsed_s` | float | simulation seconds since the plan started |

`/fleet/robot_status` (RobotStatus, 2 Hz per robot): `pose` (from TF, `map`); `state` = `NAVIGATING` (a plan is
running **or** the robot's `navigate_to_pose` action has an active goal, e.g. a depot goal or RViz),
`BLOCKED` (the same + yielding), otherwise `IDLE`; `current_target_location` and `onboard_request_ids` are only
filled while a plan is running. The load fields are 0 (the plan message has no weight).

## 4. `robots.yaml` (Task 3, single source of truth)

`src/campus_delivery_navigation/config/robots.yaml`, per robot:

| Key | Value (heavy / agile) | Used by |
|-----|-----------------------|---------|
| `robot_radius` | 0.63 / 0.35 (circumscribed radius of the footprint) | `traffic_manager`; the costmap if the footprint is empty |
| `footprint` | rectangular polygon, body + margin (heavy 0.87×0.91, + 3 cm; agile 0.53×0.45, + 1 cm) | costmaps, collision_monitor |
| `body` | `[0.81, 0.85]` / `[0.51, 0.43]` | `robot_obstacle_scan` (the box drawn for the other robots, without margin) |
| `priority` | 1 / 2 | `traffic_manager`: in a conflict the **smaller number waits** (heavy yields to agile) |
| `inflation_radius`, `cost_scaling_factor` | 1.10 / 0.70, 3.0 / 3.0 | costmap |
| `max_vel_x`, `max_vel_theta`, `max_accel_x`, `max_accel_theta`, `lookahead_dist` | `max_vel_x` 0.7 / 1.0 m/s | RPP, velocity_smoother |
| `local_costmap_size`, `obstacle_max_range` | 8 / 5 m, 6 / 4 m | local costmap |
| `collision_time` | 1.0 / 0.6 s | collision_monitor: stops this long before a contact |
| `slowdown_radius` | 1.3 / 0.7 m | collision_monitor: half speed if something is within this radius |

agile's `max_vel_x` was 0.6 m/s until 2026-12-21; all simulation results in this repository were measured at 0.6 m/s.

If the robot size changes (Task 1, URDF), `body`, `robot_radius` and `footprint` are updated together;
Task 2 (`robot_specs`) reads the same values from this file.

## 5. Robots seeing each other

heavy's LiDAR is at 0.51 m (Panther); agile's body (Jackal) is lower than that and its cargo basket is invisible to
the LiDAR, so heavy **cannot see** agile. (With the box robots it was 0.68 m / ~0.23 m.)
Solution: for each robot, `robot_obstacle_scan` makes a virtual scan (`/<ns>/robots_scan`) from the TF poses of the
others; a separate `ObstacleLayer` (`robots_layer`) in both costmaps processes it. Because the layer has its own
grid, it clears the whole circle on every update (no old robot positions stay) without deleting real obstacles in
the LiDAR layer. Turn it off with `robot_awareness:=false`.

## 6. Right-of-way rule

`traffic_manager` (one node for the whole fleet) compares the next 4 m of each robot's plan:

1. There is a conflict if the robots are closer than 6 m and their plans pass closer than `r1 + r2 + 0.3 m`.
2. If one robot is **already** on the other's path, it goes first (clears the path) and the other waits.
3. Otherwise the one with the smaller `priority` waits (heavy yields to agile; the reverse until 2026-12-11).
4. When the conflict has been gone for 1 s, the waiting robot continues.
5. Deadlock breaker: after a robot has waited 20 s, the roles are swapped for 10 s.
6. A robot that has finished its goal (parked) makes nobody wait; the other robot plans around it.
7. **Same goal:** if the goals of the two robots are closer than 1.5 m (same stop), the robot already within 2 m of
   its goal holds the stop; otherwise the lower-priority one waits, and the **roles never swap** (the deadlock
   breaker is off in this case). Goal = last point of `/<ns>/plan` (plans that start at the robot's position; Task
   4's distance queries do not count). A waiting robot farther than 6 m from the goal keeps driving.

**Loading bays (`config/bays.yaml`):** at the distribution center heavy (−61.0, 91.2) and agile (−58.0, 91.5), side
by side, 3 m apart. `bays` in `campus_layout.yaml` take precedence if present (Task 1). Only for stops driven
through `plan_executor`. Task 4's depot mode sends its own poses directly to `navigate_to_pose`: the depot
(heavy) 2.5 m to the left of the stop and ≥ 2.5 m from the building, the carrier (agile) 2.5 m to the right. Both
arrangements agree (heavy left, agile right).

Waiting does not cancel the Nav2 goal; the robot just stands still. That is why
`progress_checker.movement_time_allowance` is 25 s (> 20 s of waiting). Parameters: the `traffic_manager` ROS
parameters (`trigger_distance`, `lookahead`, `margin`, `plan_timeout`, `release_delay`, `max_wait`, `swap_time`).

## 7. Planning by robot size

Both robots have a rectangular polygon footprint (heavy: body + 3 cm, agile: body + 1 cm). The planner
(SmacPlanner2D) and RPP use it: heavy (Panther) has an inscribed radius of 0.435 m, so it needs at least 0.87 m of
free width and **never produces a plan** through the 0.80 m garden gate (`ComputePathToPose` error 207). agile
(Jackal, inscribed radius 0.225 m) passes. (Until 2026-12-18, box robots: 0.405 / 0.19 m, gate 0.70 m.) Task 4 can
use this instead of `narrow_only`: no plan ⇒ `math.inf`. Inflation: heavy 1.10 m (prefers wide paths), agile
0.70 m (narrow paths are cheap).

## 8. Walking students

- The robots see pedestrians **only with the LiDAR** (local + global costmap obstacle_layer, replanning at 1 Hz, RPP collision check).
- `collision_monitor` (Nav2) is the last safety layer: it simulates the footprint forward at the current speed and slows down/stops `collision_time` before a contact (LiDAR + `robots_scan`). The `robots_scan` source has `source_timeout: 0.0`: if this auxiliary source hangs, the robot is not stopped (2026-12-18). Recovery order: wait first, then back up, spin last (`behavior_trees/`).
- `ros2 launch campus_delivery_navigation pedestrians.launch.py` starts the 14 people in `config/pedestrians.yaml`
  (0.7–1.3 m/s, walking back and forth). Those with `attentive: false` do not notice the robot and only stop before
  entering its body; avoiding them is the robot's job. By default these are Task 1's animated people;
  `actors:=false` uses the older cylinders (radius 0.25 m, height 1.7 m) of `pedestrian_sim`.

## 9. Closed paths

`closure_manager` publishes the closed zones of `config/closures.yaml` as `/keepout_filter_mask`; the Nav2
`KeepoutFilter` in each robot's global costmap treats them as obstacles, and the robot switches to an alternative path
at the next replanning (≤ 1 s). If there is no alternative, the goal fails after the recovery attempts
(`plan_executor` → `missed_stops`). Defined ids: `square_center`, `garden_gate`, `east_walkway`, `albert_lawn` (all open at start).

**Physical barrier (`closure_mode`, default `both`):** when a zone closes, an orange construction fence is placed in
Gazebo (`/world/<world>/create`; when it opens, `set_pose` moves it below the ground). The fence positions are
`barriers: [[x1, y1, x2, y2], ...]` in `closures.yaml`, otherwise the outline of the zone. If a robot (TF) or a
pedestrian (`/pedestrians/poses`) is within `barrier_clearance` (1 m) of the fence, the fence is not placed and is
retried every second (so nobody ends up inside the box).

| `closure_mode` | What happens | What it tests |
|---|---|---|
| `keepout` | mask only (old behaviour) | a closure that is **announced** to the fleet |
| `physical` | fence only, no mask | the robot **noticing the fence itself** with the LiDAR and replanning from the costmap |
| `both` | fence + mask | realistic: the path is physically closed and the fleet knows it |

Known limit: the test pedestrians (`pedestrian_sim`) do not know about the fences and can walk through a closed square.

**Loading bays:** `plan_executor` uses a location's `bays.<robot>` pose (if present) instead of `pose`, so two robots
going to the same point do not wait for each other. Adding `bays` to `campus_layout.yaml` is Task 1's decision;
without them the behaviour is unchanged.

**Scenario (`scenario_runner`):** `config/scenarios/demo.yaml` sends events in order at simulation times (`submit` cargo
requests, `close` / `open` a path). `ros2 launch campus_delivery_navigation scenario.launch.py [scenario:=...] [pedestrians:=false]`,
while bringup is running. Every run sends the same events at the same times, so the metrics are comparable.
A scenario without a `submit` event (e.g. `config/scenarios/depot.yaml`; the depot mode runs with `fleet:=false`) does not wait
for fleet_manager and starts counting as soon as the simulation clock starts.

## 9b. Slow zones (speed filter)

`speed_zone_manager` publishes the active zones of `config/speed_zones.yaml` as `/speed_filter_mask` (cell value =
percentage of `max_vel_x`). While the robot is in a zone, the Nav2 `SpeedFilter` in the global costmap publishes
`/<ns>/speed_limit`, and RPP limits its speed. Where zones overlap, the lower value wins. Zones: `campus_square` 60%,
`distribution_center` 40%, `student_center_entrance` 50%, `dining_hall_entrance` 50%, `library_entrance` 50% (off at
start), and the gates `garden_gate` and `dorm_corridor_gate` 35% (2026-12-18; 5 × 3 m around the gate, 0.35 m/s for
agile). At run time: `enable:<id>` / `disable:<id>` on `/fleet/speed_zones`.

In addition, the speed is halved if at least 4 points (a pedestrian, the other robot, a wall in a narrow passage) are
inside the `SlowNear` circle of `collision_monitor` (heavy 1.3 m, agile 0.7 m; `robots.yaml` `slowdown_radius`).

## 10. Metrics

For every `navigate_to_pose` goal (follow_waypoints opens one per stop), `nav_metrics` writes a CSV row to
`~/.ros/campus_metrics/nav_metrics_<date>_<time>.csv` (`metrics_dir:=`).

| Column | Meaning |
|--------|---------|
| `duration_s`, `result`, `distance_m` | time to arrive, result (succeeded/aborted/canceled), distance driven |
| `replans` | a new plan to the same goal deviating > 0.5 m from the old one (Nav2's identical plan every second does not count) |
| `recoveries` | number of Nav2 recovery behaviours |
| `yield_s` | time spent waiting to yield to the other robot |
| `min_clearance_m` | smallest gap between the real body and the closest thing (LiDAR points, the other robot's body, pedestrians) |
| `collisions`, `near_misses` | number of times the gap fell below 0.03 m / 0.20 m (once per approach) |

## 11. Launch

```bash
ros2 launch campus_delivery_navigation navigation.launch.py                         # heavy + agile, everything on
ros2 launch campus_delivery_navigation navigation.launch.py robots:=agile
ros2 launch campus_delivery_navigation navigation.launch.py robot_awareness:=false traffic:=false \
    collision_monitor:=false keepout:=false speed_zones:=false executor:=false metrics:=false  # plain Nav2
ros2 launch campus_delivery_navigation pedestrians.launch.py                        # walking students
ros2 topic pub --once /fleet/blocked_paths std_msgs/msg/String "{data: 'close:square_center'}"
ros2 launch campus_delivery_navigation navigation.launch.py closure_mode:=physical   # the robot sees the fence itself
ros2 launch campus_delivery_navigation scenario.launch.py                           # demo scenario
```
