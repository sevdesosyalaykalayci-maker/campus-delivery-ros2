#!/bin/bash
# record_run.sh OUTDIR SEED : record the whole screen while the three-stop demo runs
OUT=$1; SEED=${2:-1}
source /opt/ros/jazzy/setup.bash; source ${REPO:-$HOME/campus-delivery-ros2}/install/setup.bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=claudetest ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET GZ_IP=127.0.0.1
export DISPLAY=${DISPLAY:-:1}
mkdir -p $OUT
ffmpeg -loglevel error -y -f x11grab -draw_mouse 0 -framerate 15 -video_size 1920x1080 -i :1 \
  -c:v libx264 -preset ultrafast -crf 20 -pix_fmt yuv420p $OUT/screen_raw.mkv < /dev/null &
FF=$!
sleep 3
timeout 3000 ros2 run campus_delivery_tasks three_stop_demo --ros-args -p seed:=$SEED > $OUT/demo.log 2>&1
sleep 5
kill -INT $FF; wait $FF
echo REC_DONE
