#!/bin/bash
# Bring up the 3-stop demo world for screen recording: headless server + bringup (AMCL, Nav2),
# then RViz (top-left) and three Gazebo GUI clients (overview, heavy follow, agile follow), and pedestrians.
# Usage: video_up.sh OUTDIR     (prints UP_DONE when everything is running)
OUT=$1; D=$(dirname "$(realpath "$0")")
bash $D/kill77.sh >/dev/null 2>&1
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
ros2 launch campus_delivery_bringup bringup.launch.py gui:=false rviz:=false localization:=true start:=station fleet:=false > $OUT/bringup.log 2>&1 &
for i in $(seq 120); do [ $(grep -c "lifecycle_manager_navigation.*Managed nodes are active" $OUT/bringup.log) -ge 2 ] && break; sleep 3; done
echo "nav active: $(grep -c 'lifecycle_manager_navigation.*Managed nodes are active' $OUT/bringup.log)"
ros2 launch campus_delivery_navigation pedestrians.launch.py > $OUT/pedestrians.log 2>&1 &
sleep 20
bash $D/windows_up.sh $OUT | tail -1
echo UP_DONE
