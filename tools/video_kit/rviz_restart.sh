#!/bin/bash
D=$(dirname "$(realpath "$0")"); OUT=$1
bash $D/stop_rviz.sh
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET DISPLAY=${DISPLAY:-:1}
date +%s.%N > $OUT/rviz_restart_t0
rviz2 -d $D/map_view.rviz --ros-args -p use_sim_time:=true > $OUT/rviz2.log 2>&1 &
sleep 6
${PY:-python3} $D/place.py | tail -1
date +%s.%N > $OUT/rviz_restart_t1
echo RVIZ_DONE
