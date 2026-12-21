# Campus Delivery: Cooperative Multi-Robot Cargo Delivery on the Boğaziçi University South Campus

ROS 2 Jazzy · Gazebo Harmonic · Nav2 · SLAM Toolbox

Two robots with different sizes and capacities, **heavy** (Husarion Panther body) and **agile**
(Clearpath Jackal body), deliver cargo in a simulated model of the South Campus. The system maps the
campus, localizes both robots, assigns cargo requests, plans multi-stop routes and avoids walking
pedestrians.

- Demo video: [docs/final/2026-12-21_demo_seed11_4view.mp4](docs/final/2026-12-21_demo_seed11_4view.mp4)
- Technical documents (in Turkish):
  - [docs/SETUP.md](docs/SETUP.md): installation from scratch (Ubuntu, ROS 2, NVIDIA driver)
  - [docs/INTERFACES.md](docs/INTERFACES.md): topics, TF frames, services and actions
  - [docs/interfaces/navigation.md](docs/interfaces/navigation.md): navigation interface in detail
  - [docs/KAMPUS_PLANI.md](docs/KAMPUS_PLANI.md): scaled campus plan and world generation
  - [docs/ROBOTLAR.md](docs/ROBOTLAR.md): robot models and odometry calibration
- Raw experiment results: [docs/results/](docs/results/)

## Installation

Requires Ubuntu 24.04 with ROS 2 Jazzy.

```bash
git clone https://github.com/sevdesosyalaykalayci-maker/campus-delivery-ros2.git ~/campus-delivery-ros2
cd ~/campus-delivery-ros2
./setup/install_deps.sh          # once (asks for sudo)
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash        # in every new terminal
```

## Running

```bash
# everything: Gazebo + 2 robots + SLAM + map merging + Nav2 x2 + fleet_manager + RViz
ros2 launch campus_delivery_bringup bringup.launch.py
ros2 launch campus_delivery_bringup bringup.launch.py use_nvidia:=true   # NVIDIA GPU on a hybrid laptop

# saved map + AMCL; the robots start next to the station of the "3 tours" scenario
ros2 launch campus_delivery_bringup bringup.launch.py localization:=true start:=station

# walking pedestrians are not part of bringup; start them in a second terminal:
ros2 launch campus_delivery_navigation pedestrians.launch.py

# short three-stop scenario: 3 random stops out of 10 nearby points
# (start bringup with start:=station fleet:=false)
ros2 run campus_delivery_tasks three_stop_demo                          # -p seed:=4 repeats the same choice

# moving-depot mission used for the final run: heavy carries the parcels to a meeting stop, agile
# loads there and delivers (start bringup with localization:=true start:=station)
ros2 launch campus_delivery_tasks mobile_depot.launch.py \
  mission_file:=$(ros2 pkg prefix campus_delivery_tasks)/share/campus_delivery_tasks/config/mobile_depot_1tur.yaml

# sample cargo requests -> task assignment + route plan
ros2 run campus_delivery_tasks demo_requests

# teleoperation (e.g. agile)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/agile/cmd_vel
```

In RViz, the first "2D Goal Pose" tool sends a goal to heavy and the second one to agile. The
"campus markers" group shows stop names, narrow passages, closable zones, robot labels (state, parcels
on board, next stop), pedestrians and delivery plans (`campus_markers.py`, started by
`sim.launch.py`).

## Packages

| Package | Contents |
|---------|----------|
| `campus_delivery_interfaces` | CargoRequest, RobotStatus, PlanStop, DeliveryPlan, SubmitCargoRequests |
| `campus_delivery_description` | xacro models of heavy and agile (LiDAR, IMU, wheel encoders) |
| `campus_delivery_gazebo` | world generator (from `campus_layout.yaml`), bridges, `sim.launch.py` |
| `campus_delivery_slam` | EKF odometry, one slam_toolbox per robot, `robot_scan_filter`, known-pose `map_merger` (`/map`) |
| `campus_delivery_navigation` | one Nav2 stack per robot from a single template (RPP + SmacPlanner2D) |
| `campus_delivery_tasks` | task assignment + multi-stop routing (`planning.py`), `fleet_manager` |
| `campus_delivery_bringup` | launch file that starts everything + RViz configuration |

Other folders: `legacy/` keeps earlier versions of the world and the robots (not built), and
`tools/video_kit/` has the scripts used to record the demo video.

## Tests

```bash
colcon test && colcon test-result --verbose
```
