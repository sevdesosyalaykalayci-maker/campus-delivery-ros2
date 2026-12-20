# kill every process of the isolated test (ROS_DOMAIN_ID 77 or GZ_PARTITION claudetest)
for p in $(pgrep -f "gz|ruby|ros|python3|bag|bridge|nav2|amcl|ekf|slam"); do
  [ "$p" = "$$" ] && continue; [ "$p" = "$PPID" ] && continue
  tr '\0' '\n' < /proc/$p/environ 2>/dev/null | grep -qE "^ROS_DOMAIN_ID=77$|^GZ_PARTITION=claudetest$" && kill -9 $p 2>/dev/null
done
source /opt/ros/jazzy/setup.bash; sleep 2; fastdds shm clean >/dev/null 2>&1
true
