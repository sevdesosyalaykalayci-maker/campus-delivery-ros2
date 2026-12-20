#!/bin/bash
# stop_gui.sh NAME : kill the Gazebo GUI client started with gz_NAME.config (and its child)
NAME=$1
for p in $(pgrep -f "gz_${NAME}.config"); do
  [ "$p" = "$$" ] && continue
  pkill -9 -P $p 2>/dev/null; kill -9 $p 2>/dev/null
done
true
