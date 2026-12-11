#!/usr/bin/env bash
# Save the current maps of a running SLAM session (Görev 2, KT1).
#
#   bash save_maps.sh [folder]          default folder: ~/campus_delivery_maps/<date_time>
#
# Writes, for every robot <ns> and for the merged map:
#   <folder>/campus.{pgm,yaml}          merged /map (what Nav2 uses)       nav2 map_saver_cli
#   <folder>/<ns>.{pgm,yaml}            robot's own SLAM map (frame <ns>/map) map_saver_cli
#   <folder>/<ns>_posegraph.{posegraph,data}  slam_toolbox pose graph, for localization mode
#                                             (slam_toolbox serialize_map service)
set -euo pipefail
OUT="${1:-$HOME/campus_delivery_maps/$(date +%Y%m%d_%H%M%S)}"
OUT="$(realpath -m "$OUT")"
ROBOTS="${ROBOTS:-heavy agile}"
mkdir -p "$OUT"

save_grid() {   # topic, file prefix (a map is published only after the robot has moved)
  if ros2 run nav2_map_server map_saver_cli -t "$1" -f "$2" --ros-args -p use_sim_time:=true \
       -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 >/dev/null 2>&1; then
    echo "  $1 -> $2.pgm/.yaml"
  else
    echo "  WARNING: no map on $1 (has that robot moved yet?)"
  fi
}

echo "saving maps to $OUT"
save_grid /map "$OUT/campus"
for ns in $ROBOTS; do
  save_grid "/$ns/map" "$OUT/$ns"
  ros2 service call "/$ns/slam_toolbox/serialize_map" slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$OUT/${ns}_posegraph'}" | grep -q "result=0" \
    && echo "  /$ns pose graph -> $OUT/${ns}_posegraph.posegraph/.data" \
    || echo "  WARNING: /$ns serialize_map failed"
done
ls -1 "$OUT"
