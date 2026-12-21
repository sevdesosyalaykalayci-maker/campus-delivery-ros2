# ME 48B Final Report (draft): Cooperative Multi-Robot Cargo Delivery on Boğaziçi South Campus

Draft, 20 December 2026 · Team: Hüseyin, Sude, Sevde, Selçuk

## 1. Problem

Two heterogeneous robots deliver cargo on a real-scale simulation of Boğaziçi University’s South Campus (about 190 m × 180 m) in ROS 2 Jazzy and Gazebo Harmonic. The system maps the campus, localizes both robots, plans who carries which parcel in which order, and drives them through pedestrians, a temporarily closed square and narrow gates.

The two robots differ on purpose, so that task allocation matters:

| Robot | Body | Size | Capacity | Max speed | LiDAR |
| --- | --- | --- | --- | --- | --- |
| heavy | Husarion Panther, skid-steer | 0.81 × 0.85 m | 50 kg | 0.8 m/s | 20 m, 720 beams |
| agile | Clearpath Jackal, skid-steer | 0.51 × 0.43 m | 8–20 kg | 1.2 m/s | 12 m, 360 beams |

heavy cannot pass the 0.80 m garden gate, so only agile can reach `garden_cafe`. Requests arrive as (id, weight, pickup, drop-off, priority) at the `distribution_center`; the fleet must deliver all of them in the shortest total time.

The work is split into four tasks, one per member: (1) world and robots, (2) SLAM, localization and map merging, (3) navigation and obstacle avoidance, (4) task allocation and routing.

## 2. KPIs

Eight of the nine KPIs are met in the final demo run. Pedestrian contacts are still open, and the two mapping KPIs are met on recorded drives but not yet in live mapping. Each target follows from a physical margin: the 0.80 m gate leaves agile (0.49 m footprint) 0.155 m on each side, so localization error must stay at or below 0.3 m.

| KPI | Target | Result | Status | Task |
| --- | --- | --- | --- | --- |
| Localization error, AMCL RMSE, with pedestrians | ≤ 0.3 m | final demo: heavy 0.24 m, agile 0.27 m (peaks 0.99 / 0.93 m) | met | 2 |
| Map accuracy, IoU at τ = 0.15 m | ≥ 0.7 | 0.74 merged map (recorded drives); 0.28 live | met (recorded) | 2 |
| SLAM pose error, RMSE | ≤ 0.3 m | 0.20 m full tour (recorded); 0.98 m live | met (recorded) | 2 |
| Map sharing latency | ≤ 2 s | ~1.5 s | met | 2 |
| Narrow gate passage, agile | 100 % | café gate 4/4 in, 4/4 out; corridor gate 4/4 | met | 3 |
| heavy refused at 0.70–0.80 m gates | 100 % | planner never routes heavy through them | met | 3 |
| Pedestrian contacts | 0 | final demo 5 (4 in tour 1); 0 when tour 1 was repeated after a pedestrian route change | not met | 3 |
| Deliveries completed, final demo (3 tours, 9 deliveries) | 9/9 | 9/9 in 17 min simulated time | met | all |
| Total delivery time with en-route top-up | lower than without | 21.5 → 20.6 min mean, never worse over 10 seeds (offline) | met | 4 |

Task 3 and Task 4 targets are draft values; the owners should confirm them.

## 3. System and ROS node graph

One launch file (`campus_delivery_bringup/bringup.launch.py`) starts about 50 processes: Gazebo, one Nav2 stack and one localization stack per robot under the namespaces `/heavy` and `/agile`, and the fleet nodes. Seven packages split the code by task:

| Package | Task | Main nodes |
| --- | --- | --- |
| `campus_delivery_gazebo`, `campus_delivery_description` | 1 | world generator, robot models, `ros_gz_bridge`, `pedestrian_sim` |
| `campus_delivery_slam` | 2 | `ekf_node`, `robot_scan_filter`, `slam_toolbox`, `map_merger`, `map_server` + `amcl`, `localization_error` |
| `campus_delivery_navigation` | 3 | Nav2, `robot_obstacle_scan`, `traffic_manager`, `closure_manager`, `speed_zone_manager`, `gate_clearer`, `plan_executor`, `nav_metrics`, `scenario_runner` |
| `campus_delivery_tasks`, `campus_delivery_interfaces` | 4 | `fleet_manager`, `mobile_depot_manager`, messages and services |
| `campus_delivery_bringup` | all | launch files, RViz |

The TF tree is `map → <ns>/odom → <ns>/base_footprint → <ns>/lidar_link`. The EKF publishes `odom → base_footprint`; AMCL publishes `map → odom` in delivery mode, and in mapping mode slam_toolbox publishes `<ns>/map → <ns>/odom`, with a fixed `map → <ns>/map` at each robot’s spawn pose.

![](figures/node_graph.png)

*Figure 1: ROS node graph, grouped by task (one SLAM/localization and one Nav2 stack per robot).*

![](figures/tf_tree.png)

*Figure 2: TF tree. AMCL owns map → odom in delivery mode; in mapping mode each robot’s SLAM owns its own map frame.*

## 4. Methods

### 4.1 World and robots (Task 1)

The world is generated from one file, `campus_layout.yaml`: building outlines were traced from OpenStreetMap and the campus orienteering map, then written into an SDF by a generator script. It contains the South Square, eight named delivery locations, trees, benches, street furniture and two narrow gates: the 0.80 m garden gate (agile only) and the dorm corridor gate (widened from 0.84 m to 1.80 m on 2026-12-20). Students are animated Gazebo actors moved by `pedestrian_sim`; the LiDARs see them, but they have no physics. Each robot carries a 2D LiDAR, an IMU, wheel encoders and GNSS.

### 4.2 SLAM, localization and map merging (Task 2)

**Odometry.** `robot_localization` fuses wheel odometry and IMU yaw rate in an EKF (Moore and Stouch, 2014).

**SLAM.** Each robot runs `slam_toolbox` in asynchronous mode (Karto correlative scan matcher, Ceres pose-graph solver; Macenski and Jambrecic, 2021). The scan matcher scores candidate poses around the odometry prediction and scales each score by a penalty on its distance from odometry: `response × max(1 − 0.2·d² / distance_variance_penalty, minimum_distance_penalty)`, and the same for angle. On the real-scale campus only about 9 % of agile’s 12 m LiDAR beams hit a surface on open roads, so a scan slid along the road scores almost as well as the true pose. We therefore trusted odometry more: `distance_variance_penalty` 0.5 → 0.1 and `angle_variance_penalty` 1.0 → 0.3, chosen out of 13 settings.

**Map merging.** Each robot map lives in its own frame `<ns>/map`, which starts at the robot’s spawn pose, so `map → <ns>/map` is a known rigid transform. `map_merger` maps every cell of the global grid back into each robot map (inverse mapping) and combines them as occupied > free > unknown.

**Localization.** For deliveries, AMCL runs on the saved plan map (Thrun et al., 2005, §8.3) with the likelihood-field sensor model (§6.4). AMCL uses 60 beams by default; on heavy’s western road only about 45 of 720 beams return within 20 m, which left 3–6 informative beams, and the filter diverged. Raising `max_beams` to 360 fixed it (RMSE 39 m → 0.30 m on the same recording).

**Evaluation.** `localization_error` compares the estimated pose with Gazebo’s ground truth. To compare SLAM settings fairly, a robot is driven on ground truth while all sensor data is recorded, and `slam_toolbox` is replayed offline on the same bag with each setting.

### 4.3 Navigation and obstacle avoidance (Task 3)

Both Nav2 stacks are generated from one template (`nav2_template.yaml` + `robots.yaml`). SmacPlanner2D plans with each robot’s rectangular footprint, so heavy is never routed through the narrow gates; Regulated Pure Pursuit (RPP) follows the path. Costmap filters add closures (KeepoutFilter, plus a physical fence in Gazebo) and slow zones (SpeedFilter: 0.28 m/s at the distribution center, 0.42 m/s on the square, 0.70 m/s elsewhere). `robot_obstacle_scan` publishes each robot’s body to the other’s costmap, `traffic_manager` applies a yielding rule in narrow passages, and `collision_monitor` slows and stops in front of pedestrians. A custom behavior tree waits before backing up or spinning, and narrow gates are crossed straight along the gate axis.

### 4.4 Task allocation and routing (Task 4)

The baseline `fleet_manager` assigns requests by greedy cheapest insertion with capacity and robot eligibility (heavy cannot serve `garden_cafe`), followed by local search. The main contribution of Task 4 is the mobile-depot mode, described below.

**Problem.** heavy acts as a mobile depot: instead of waiting at a fixed hub, it follows a predefined timetable from stop to stop. agile is the carrier: it takes at most Y parcels per trip (Y = 3), can only be loaded while heavy is parked at a stop, and distributes the parcels to the delivery points, including those behind narrow gates that heavy cannot pass. The objective is to minimize the time of the last delivery (makespan), with ties broken by shorter total travel distance. This is a time-dependent capacitated vehicle routing problem with a mobile depot, a variant of the CVRP, and is NP-hard. Three constraints apply: (1) at most Y parcels per tour; (2) if agile arrives at a depot stop before heavy, it waits there until the depot arrives, and loading must finish before the depot's scheduled departure; (3) a depot stop cannot be a narrow-gate location. Times are simulation seconds from mission start, rendezvous only takes place where the depot is parked (the carrier does not intercept the depot while it is moving), and travel time is path length divided by speed.

**Planner.** The planner (`mobile_depot.py`) is pure Python and independent of ROS, so unit tests, brute-force comparisons and large numbers of offline scenarios can be run without starting Gazebo. It has three layers. First, the order of the points within a tour is the shortest open TSP path, computed exactly with Held–Karp (Held and Karp, 1962) up to 9 points and by nearest neighbor with 2-opt beyond that; the result is stored for every possible end point, because the path to the next rendezvous depends on where the current tour ends. Second, for a fixed sequence of tours, dynamic programming selects the depot stop at which each tour is loaded (Figure 6). Each state is defined by the tour index, the depot stop and the last point visited, and stores the earliest time at which the state can be reached. Since arriving early is never disadvantageous (the carrier can wait), keeping only the earliest time per state is sufficient, and this layer is therefore exact. Third, the assignment of parcels to tours is improved by local search, starting from nearest-neighbor and angular-sweep solutions and using three neighborhoods: swapping the order of two tours, moving a parcel to another tour, and exchanging parcels between tours. The difficult part of the problem, namely which stop serves each tour and the order within each tour, is thus solved exactly, and only the split of parcels into tours is heuristic. Fifteen parcels are planned in under 0.02 s.

![](figures/dp_stages.png)

*Figure 6: dynamic programming over a fixed sequence of three tours (schematic). Columns are tours and rows are depot stops; each node holds the earliest time at which the tour can be finished if it is loaded at that stop. Empty nodes mark stops where the depot is not present at that time. The bold line is the chosen sequence of rendezvous, which follows the depot along its timetable.*

OR-Tools was considered but not used: a depot whose location changes over time can only be modeled there with a copy of the depot node per stop and time windows, which enlarges the model and adds a dependency. A MILP formulation is feasible for small instances, but the dynamic mode requires an answer well under a second at every loading.

**Dynamic mode.** Parcels arrive over time (five at the start, then one every 20 s, up to 15), with destinations drawn at random from the named delivery points. The plan is rebuilt with all pending parcels when agile sets off and once more when loading starts, and only the first tour is executed (rolling horizon). The second replan is needed because the trip to the rendezvous takes one to two minutes, during which several new parcels can arrive.

**En-route top-up.** After each delivery, if agile still carries parcels and parcels are also waiting at the depot, two options are re-planned and compared: continuing with the parcels on board before returning to the depot, or returning to the depot immediately to fill up to capacity. agile returns early if this brings the finish time forward by at least 5 s. Because the decision is taken again after every delivery, a single-step (greedy) decision is sufficient.

**Execution.** The executor node (`mobile_depot_manager`) drives heavy with Nav2 `navigate_to_pose`, sends agile's deliveries to Task 3's `plan_executor` over `/fleet/plans`, and publishes the mission state on `/fleet/depot_mission`. Several design decisions were driven by issues observed in simulation. heavy parks 2.5 m to one side of the stop and agile loads 2.5 m to the other side, so that the stop itself remains free for deliveries; heavy parks at least 2.5 m from building façades; heavy does not leave while agile is loading; and failed Nav2 goals are retried after clearing the costmap. Travel costs are the Nav2 path lengths between all pairs of named points, computed at mission start and refreshed while agile is stationary.

## 5. Results

### 5.1 Mapping

The odometry penalty cut SLAM error by a factor of 1.4 to 4.3 on every recorded drive and lifted the merged map to IoU 0.74 (target 0.7).

| Recorded drive (ground-truth driven, replayed offline) | Old setting (0.5 / 1.0) | New setting (0.1 / 0.3) |
| --- | --- | --- |
| agile, east campus, 14 waypoints | 0.68 m, IoU 0.27 | 0.16 m, IoU 0.79 |
| heavy, South Square crossing, 26 min | 0.50 m, IoU 0.52 | 0.15 m, IoU 0.76 |
| heavy, full tour, 60 waypoints, 90 min | 0.28 m, IoU 0.55 | 0.20 m, IoU 0.73 |
| Merged map (heavy full tour + agile east) | – | IoU 0.74 (west 0.72, east 0.83), mean wall distance 0.12 m |

Coverage of the merged map is 38 %: the south-east was not mapped, because agile’s recording there drifted 2.3 m and was left out. Figure 3: SLAM error per setting; Figure 4: merged map over the true surfaces.

![](figures/slam_settings.png)

*Figure 3: SLAM position error on three recorded drives, old vs. new odometry penalty.*

![](figures/merged_map.png)

*Figure 4: merged SLAM map (black) over the true surfaces from the Gazebo world (red). IoU 0.74.*

**Live mapping is not solved.** When heavy maps on its own, navigating on its SLAM map, the error grows to 0.98 m RMSE (IoU 0.28). The cause is not CPU load: replaying the live run’s own data offline drifts by the same amount, and six other settings did not bring it below 0.78 m. Deliveries therefore use the plan map with AMCL.

### 5.2 End-to-end demo and localization with pedestrians

The final demo has three tours. In each tour heavy carries the parcels from the station to a meeting point, agile takes them over there, and agile delivers them to points heavy cannot reach, ending at the garden café. Both robots localize with AMCL on the saved plan map among 14 walking pedestrians. All 9 deliveries were completed in 17 minutes of simulated time (37 minutes wall clock).

| Run | Scenario | heavy RMSE (max) | agile RMSE (max) | Deliveries |
| --- | --- | --- | --- | --- |
| Earlier run 1 | 6 requests, square closed 60–300 s | 0.30 m (0.67 m) | 0.29 m (1.42 m) | 4/6 |
| Earlier run 2 | same | 0.32 m (1.74 m) | 0.48 m (1.71 m) | 5/6 |
| **Final demo** | **3 tours, 9 deliveries, 14 pedestrians** | **0.24 m (0.99 m)** | **0.27 m (0.93 m)** | **9/9** |

In the final demo both robots met the 0.3 m target, with lateral error RMSE of 0.14 m (heavy) and 0.16 m (agile) and heading error RMSE of about 1°. The error was above 0.3 m for 22 % of the time, in short peaks up to 1 m on open stretches (Figure 5). Where precision matters, it stayed low: within 8 m of the garden café gate, agile’s error was 0.19 m RMSE and at most 0.26 m, and it passed the gate without contact. In the earlier runs, agile’s error rose to 1.6 m while it waited inside the fenced café garden, and both runs lost a delivery at the old 0.84 m corridor gate while localization was accurate (0.11–0.15 m); that gate is now 1.80 m wide. The tours of the final demo were sequenced by a temporary script, because the Task 4 manager does not yet support this scenario.

![](figures/amcl_error_final.png)

*Figure 5: AMCL position error against Gazebo ground truth in the final demo (2 s moving average). Both robots stay under 0.3 m RMSE; short peaks occur on open stretches.*

### 5.3 Navigation

After three rounds of fixes, agile passed the café gate 4/4 inbound and 4/4 outbound with no contact, and the corridor gate 4/4. heavy reached the dining hall 2/2 with pedestrians walking in its way and no deadlock, with 1–3 light contacts per run.

### 5.4 Task allocation

In the offline mobile-depot simulation (15 parcels, 5 at start and one every 20 s, 10 seeds), the en-route top-up shortened the mean completion time from 21.5 to 20.6 min and was never worse; the best case went from 25.1 to 20.3 min.

## 6. Discussion and conclusion

**Real scale changes the problem.** On a 190 m campus a short-range LiDAR sees nothing in most directions. Scan matching becomes ambiguous along roads, and AMCL starves of beams. Both failures were found only by measuring against ground truth. Both were fixed by trusting the better sensor: odometry for SLAM over short distances, and all beams for AMCL.

**Limits.**

- **Live SLAM drift (~1 m) is unexplained.** The same tour driven on ground truth gives 0.20 m. The system therefore separates mapping from delivery: the delivery map is the plan map.
- **Sparse places hurt localization.** Places with few surfaces give short AMCL error peaks up to about 1 m (above 1.5 m in the fenced café garden in earlier runs). GNSS is on the robots but not yet fused.
- **Pedestrians have no physics.** Students who walk into a robot still cause light contacts.
- **The simulation is slow.** It runs at about 0.5× real time on a laptop, so the 17-minute demo takes 37 minutes of wall-clock time.
- **Task allocation assumptions.** Travel times assume a constant speed, which was tuned on straight-line distances and should be recalibrated on Nav2 path lengths. The depot timetable is fixed rather than optimized for the parcels, parcels have no priorities or deadlines, and there is a single carrier. An allocation layer for two carriers (auction-based or OR-Tools) and an OR-Tools baseline on the same scenarios are the natural next steps.
- **The demo tours are scripted.** The final demo was sequenced by a temporary script; the Task 4 manager does not yet run this scenario.

**Conclusion.** Two different robots map a real-scale campus, share one merged map and localize within 0.3 m RMSE among pedestrians. In the final demo they completed all 9 deliveries, with agile reaching the café that heavy cannot enter. The open items are live SLAM drift, short localization peaks in feature-poor areas, pedestrian contacts, and running the demo from the Task 4 manager instead of a script.

## 7. Contributions

- **Hüseyin** (Task 1): real-scale South Campus world and its generator, Panther and Jackal robot models with LiDAR, IMU and GNSS, pedestrians, gates and street furniture.
- **Sude** (Task 2): EKF odometry, SLAM tuning, known-pose map merging, AMCL localization, and the ground-truth evaluation tools for localization error and map IoU.
- **Sevde** (Task 3): Nav2 for both robots from one template, robot awareness and yielding, closures and slow zones, pedestrian-aware recovery, straight gate crossing, plan execution and navigation metrics.
- **Selçuk** (Task 4): request allocation baseline, mobile-depot planner (Held–Karp + dynamic programming + local search), dynamic mode with en-route top-up, and live Nav2 path costs.

Member surnames still need to be added.

## References

1. S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005 (§6.4 likelihood field, §8.3 Monte Carlo localization, ch. 11 GraphSLAM).
2. S. Macenski, I. Jambrecic, “SLAM Toolbox: SLAM for the dynamic world,” *JOSS*, 6(61), 2021.
3. E. Olson, “Real-time correlative scan matching,” *ICRA*, 2009.
4. T. Moore, D. Stouch, “A generalized extended Kalman filter implementation for the Robot Operating System,” *IAS-13*, 2014.
5. S. Macenski, F. Martín, R. White, J. Ginés Clavero, “The Marathon 2: A Navigation System,” *IROS*, 2020.
6. M. Held, R. M. Karp, “A dynamic programming approach to sequencing problems,” *J. SIAM*, 10(1), 1962.
