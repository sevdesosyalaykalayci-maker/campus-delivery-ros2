#!/bin/bash
# (Re)start the 4 windows on a running sim: RViz map, Gazebo overview, Gazebo follow heavy, Gazebo follow agile.
# Each follow GUI reads its target and offset from its config (follow_target/follow_offset); a single
# /gui/track message with track_mode FOLLOW (no target name) then switches every follow GUI into follow
# mode with its own target. (/gui/follow is a service and would reach only one GUI.)
OUT=$1; D=$(dirname "$(realpath "$0")")
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
for v in overview heavy agile; do bash $D/stop_gui.sh $v; done
bash $D/stop_rviz.sh
sleep 5
rviz2 -d $D/map_view.rviz --ros-args -p use_sim_time:=true > $OUT/rviz.log 2>&1 &
sleep 4
gz sim -g --gui-config $D/gz_overview.config > $OUT/gz_overview.log 2>&1 &
sleep 8
gz sim -g --gui-config $D/gz_agile.config > $OUT/gz_agile.log 2>&1 &
sleep 8
gz sim -g --gui-config $D/gz_heavy.config > $OUT/gz_heavy.log 2>&1 &
sleep 12
for i in 1 2; do
  gz topic -t /gui/track -m gz.msgs.CameraTrack -p 'track_mode: FOLLOW'
  sleep 2
done
${PY:-python3} $D/place.py | tail -1
echo WIN_DONE
