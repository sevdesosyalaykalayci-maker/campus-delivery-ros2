# Third-party meshes

The robot bodies of this project use meshes and dimensions from two open-source robot
descriptions. Each folder keeps the license of its source. The robots in this repository are
simulation models of our own ("heavy", "agile"); they are not products of, nor endorsed by,
Husarion or Clearpath Robotics.

## panther/ (heavy)

- Source: https://github.com/husarion/husarion_ugv_ros, branch `ros2`,
  commit `559e784b84c05c813b6ecfce02751d8b3966528a`, downloaded 2026-12-18
- License: Apache License 2.0, see `panther/LICENSE`. The repository has no NOTICE file.
- Files, unchanged:
  - `base.dae` ← `husarion_ugv_description/meshes/panther/base.dae`
  - `wheels/{fl,fr,rl,rr}_wheel.dae` ← `husarion_ugv_description/meshes/WH01/{fl,fr,rl,rr}_wheel.dae`
- Numbers used in `urdf/heavy.urdf.xacro` (from `urdf/panther/panther_macro.urdf.xacro`,
  `urdf/panther/base.urdf.xacro`, `config/WH01.yaml`): wheelbase 0.44 m, wheel mount point
  0.2575 m + offset 0.091 m, wheel radius 0.1825 m, width 0.14 m, mass 3.0 kg, body mass
  43 kg and inertia. The body collision box is the bounding box of `base_collision.stl`.
- Changed: frame layout, body collision (box instead of mesh), drive (Gazebo DiffDrive instead of
  ros2_control), sensors (our 2D LiDAR, IMU, GNSS), added cargo box and sensor masts.

## jackal/ (agile)

- Source: https://github.com/clearpathrobotics/clearpath_common, branch `jazzy`,
  commit `3ef850050f5b55a4b6672e94fee2fa372be74405`, downloaded 2026-12-18
- License: BSD 3-Clause, Copyright (c) 2023 clearpathrobotics, see `jackal/LICENSE`.
- Files, unchanged (two renamed):
  - `j100_base.stl` ← `clearpath_platform_description/meshes/j100/j100_base.stl`
  - `outdoor_wheel.stl` ← `clearpath_platform_description/meshes/j100/wheels/outdoor.stl`
  - `default_fender.stl` ← `clearpath_platform_description/meshes/j100/attachments/default_fender.stl`
- Numbers used in `urdf/agile.urdf.xacro` (from `urdf/j100/j100.urdf.xacro` and
  `urdf/j100/drivetrain/wheels/outdoor.urdf.xacro`): wheelbase 0.262 m, track 0.37559 m, wheel
  vertical offset 0.0345 m, wheel radius 0.098 m, width 0.040 m, mass 0.477 kg, chassis box
  0.420 × 0.310 × 0.184 m, chassis mass 16.523 kg and inertia.
- Changed: drive (Gazebo DiffDrive instead of ros2_control), sensors (our 2D LiDAR, IMU, GNSS),
  fender colour.
