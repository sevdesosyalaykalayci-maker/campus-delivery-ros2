#!/usr/bin/env bash
# H5 (Görev 2): our known-pose merger vs m-explore multirobot_map_merge, offline on saved maps.
#
#   bash compare_map_merge.sh <maps folder with heavy.yaml + agile.yaml> [out dir]
#
# m-explore is built from source in its own workspace (no Jazzy binary):
#   git clone https://github.com/robo-friends/m-explore-ros2 ~/m_explore_ws/src/m-explore-ros2
#   touch ~/m_explore_ws/src/m-explore-ros2/explore/COLCON_IGNORE
#   cd ~/m_explore_ws && colcon build --packages-select multirobot_map_merge --cmake-args -DCMAKE_BUILD_TYPE=Release
#
# map_replay.py publishes the saved maps on /<ns>/map at 1 Hz (like slam_toolbox), then each
# merger runs alone for WINDOW s: CPU = (utime+stime) / wall time over that window, then the
# merged map is saved and scored with map_quality against the world plan.
#
# m-explore known_init_poses quirk (see merging_pipeline.h setTransforms / grid_warper.cpp):
# init_pose is used as an image transform in PIXELS, inverted, and the map origins are ignored;
# the merged map's origin is always set to its centre. So a robot whose grid corner is at
# c = origin + spawn [m] needs init_pose = -c / resolution, and the saved merged map is put
# back in "map" by setting its origin to the lowest corner of the input grids.
# Run it next to your own simulation with ROS_DOMAIN_ID=77.

MAPS="$(realpath "$1")"
OUT="$(realpath -m "${2:-$HOME/campus_delivery_logs/experiments/map_merge}")"
WINDOW="${WINDOW:-60}"
HERE="$(dirname "$(realpath "$0")")"
MEXPLORE_WS="${MEXPLORE_WS:-$HOME/m_explore_ws}"
source "$MEXPLORE_WS/install/setup.bash"
mkdir -p "$OUT/params"; rm -f "$OUT"/cpu.txt

# m-explore parameter files + the corner used to put its output back in "map"
CORNER=$(python3 - "$MAPS" "$OUT" <<'PY'
import os, sys, yaml
from ament_index_python.packages import get_package_share_directory
maps, out = sys.argv[1:3]
layout = yaml.safe_load(open(os.path.join(get_package_share_directory('campus_delivery_gazebo'),
                                          'config', 'campus_layout.yaml')))
params = {'merging_rate': 4.0, 'discovery_rate': 0.05, 'estimation_rate': 0.5,
          'estimation_confidence': 0.6, 'robot_map_topic': 'map',
          'robot_map_updates_topic': 'map_updates', 'robot_namespace': '',
          'merged_map_topic': 'merged_map', 'world_frame': 'map'}
corners = []
for ns in ('heavy', 'agile'):
    m = yaml.safe_load(open(f'{maps}/{ns}.yaml'))
    sx, sy = layout['robots'][ns]['spawn'][:2]
    cx, cy = m['origin'][0] + sx, m['origin'][1] + sy
    corners.append((cx, cy))
    res = m['resolution']
    for k, v in (('x', -cx / res), ('y', -cy / res), ('z', 0.0), ('yaw', 0.0)):
        params[f'/{ns}/map_merge/init_pose_{k}'] = round(v, 3)
for name, known in (('known', True), ('unknown', False)):
    p = dict(params, known_init_poses=known)
    yaml.safe_dump({'map_merge': {'ros__parameters': p}}, open(f'{out}/params/mexplore_{name}.yaml', 'w'))
print(min(c[0] for c in corners), min(c[1] for c in corners))
PY
)
read -r CX CY <<< "$CORNER"

run() {   # run <name> <window s> <merged topic> <command...>
  local name=$1 win=$2 topic=$3; shift 3
  python3 "$HERE/map_replay.py" "$MAPS" heavy,agile 1.0 > "$OUT/replay_$name.log" 2>&1 & local rp=$!
  "$@" > "$OUT/merger_$name.log" 2>&1 & local mp=$!
  local t0; t0=$(date +%s); until [ $(( $(date +%s) - t0 )) -ge 25 ]; do sleep 1; done
  pid=$(pgrep -f -n "lib/(campus_delivery_slam/map_merger|multirobot_map_merge/map_merge)")
  local tck c0 c1 s0 s1; tck=$(getconf CLK_TCK)
  c0=$(awk '{print $14+$15}' /proc/$pid/stat); s0=$(date +%s.%N)
  t0=$(date +%s); until [ $(( $(date +%s) - t0 )) -ge "$win" ]; do sleep 1; done
  c1=$(awk '{print $14+$15}' /proc/$pid/stat); s1=$(date +%s.%N)
  echo "$name cpu_percent=$(echo "scale=1; 100*($c1-$c0)/$tck/($s1-$s0)" | bc)" \
       "rss_mb=$(( $(awk '/VmRSS/{print $2}' /proc/$pid/status) / 1024 ))" | tee -a "$OUT/cpu.txt"
  ros2 run nav2_map_server map_saver_cli -f "$OUT/merged_$name" -t "$topic" \
    --ros-args -p save_map_timeout:=10.0 > "$OUT/save_$name.log" 2>&1
  kill "$pid" "$mp" "$rp" 2>/dev/null; wait "$mp" "$rp" 2>/dev/null
}

run ours "$WINDOW" /map ros2 run campus_delivery_slam map_merger
run mexplore_known "$WINDOW" /merged_map \
  ros2 run multirobot_map_merge map_merge --ros-args --params-file "$OUT/params/mexplore_known.yaml"
run mexplore_unknown $((2 * WINDOW)) /merged_map \
  ros2 run multirobot_map_merge map_merge --ros-args --params-file "$OUT/params/mexplore_unknown.yaml"

sed -i "s/^origin:.*/origin: [$CX, $CY, 0]/" "$OUT/merged_mexplore_known.yaml"
ros2 run campus_delivery_slam map_quality "$OUT" --png "$OUT" | tee "$OUT/quality.txt"
