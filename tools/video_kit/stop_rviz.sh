#!/bin/bash
# stop the RViz started with map_view.rviz
for p in $(pgrep -f "map_view.rviz"); do
  [ "$p" = "$$" ] && continue
  kill -9 $p 2>/dev/null
done
true
