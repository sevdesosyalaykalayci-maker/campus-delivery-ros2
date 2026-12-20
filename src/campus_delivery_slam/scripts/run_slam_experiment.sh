#!/usr/bin/env bash
# One repeatable SLAM experiment, headless (Görev 2):
#   simulation + SLAM (+ optional parameter overrides) + Nav2 -> mapping_tour drives both
#   robots -> localization error CSVs -> save_maps.sh -> map_quality scores.
#
#   bash run_slam_experiment.sh <name> [overrides.yaml]
#   TOUR=my_tour.yaml bash run_slam_experiment.sh <name>     # other waypoints (make_tour)
#   TOUR_TIMEOUT=5400 bash run_slam_experiment.sh <name>     # tour time limit [s], default 3600
#   SEQUENTIAL=1 bash run_slam_experiment.sh <name>           # robots drive one after another
#     (heavy, then agile, or SEQ_ROBOTS="heavy"; TOUR_TIMEOUT per robot).  Two robots mapping at once overload a laptop:
#     SLAM skips scans and drifts (PROGRESS 2026-12-19, known issue 19).
#     (the real-scale campus tour takes ~1 h on a laptop; 1200 s cut heavy's tour at 45/60)
#
# Results in ~/campus_delivery_logs/experiments/<name>/ (CSVs, maps/, quality.txt, run logs).
# To run it next to your own simulation, isolate it first:
#   ROS_DOMAIN_ID=77 GZ_PARTITION=exp bash run_slam_experiment.sh ...
set -u
NAME="$1"; PARAMS="${2:-}"
OUT="$HOME/campus_delivery_logs/experiments/$NAME"
HERE="$(dirname "$(realpath "$0")")"
rm -rf "$OUT"; mkdir -p "$OUT"
[ -n "$PARAMS" ] && cp "$PARAMS" "$OUT/slam_params.yaml"

ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false fleet:=false \
  ${PARAMS:+slam_params:=$(realpath "$PARAMS")} > "$OUT/bringup.log" 2>&1 &
BRINGUP=$!
sleep 30
ros2 launch campus_delivery_slam ground_truth.launch.py log_dir:="$OUT" > "$OUT/ground_truth.log" 2>&1 &
GT=$!
sleep 3
if [ -n "${SEQUENTIAL:-}" ]; then
  for R in ${SEQ_ROBOTS:-heavy agile}; do
    timeout "${TOUR_TIMEOUT:-3600}" ros2 run campus_delivery_slam mapping_tour --ros-args \
      -p "robots:=['$R']" ${TOUR:+-p tour_file:=$(realpath "$TOUR")} >> "$OUT/tour.log" 2>&1
  done
else
  timeout "${TOUR_TIMEOUT:-3600}" ros2 run campus_delivery_slam mapping_tour \
    ${TOUR:+--ros-args -p tour_file:=$(realpath "$TOUR")} > "$OUT/tour.log" 2>&1
fi
sleep 3                                     # last scans into the map
bash "$HERE/save_maps.sh" "$OUT/maps" > "$OUT/save_maps.log" 2>&1
kill -INT $GT; sleep 3
kill -INT $BRINGUP; sleep 10
ros2 run campus_delivery_slam map_quality "$OUT/maps" --png "$OUT" > "$OUT/quality.txt" 2>&1
grep -E "tour (finished|ended)" "$OUT/tour.log" | sed 's/.*\]: //'
grep -E "\] n=" "$OUT/ground_truth.log" | sed 's/.*\] \[/[/'
cat "$OUT/quality.txt"
