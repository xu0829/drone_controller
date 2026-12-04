#!/bin/bash
set -euo pipefail

export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11311}
export ROS_HOSTNAME=${ROS_HOSTNAME:-localhost}
export ROS_IP=${ROS_IP:-127.0.0.1}
source /opt/ros/noetic/setup.bash
rosparam set /px4_imu/enable_xy_setpoint_stream true

TOOLS=/root/xu_drone/live
LOG=/tmp/vins_pi
mkdir -p "$LOG"
MAP_YAML=${MAP_YAML:-$TOOLS/navigation_map/xu_use.yaml}
rosparam set /static_map_publisher/yaml_file "$MAP_YAML"

if ! pgrep -f '[m]ap_publisher.py' >/dev/null; then
  python3 -u "$TOOLS/map_publisher.py" \
    > "$LOG/map_publisher.log" 2>&1 &
fi
if ! pgrep -f '[x]y_position_controller.py' >/dev/null; then
  python3 -u "$TOOLS/xy_position_controller.py" \
    > "$LOG/xy_position_controller.log" 2>&1 &
fi
if ! pgrep -f '[o]ffboard_mission.py' >/dev/null; then
  python3 -u "$TOOLS/offboard_mission.py" \
    > "$LOG/offboard_mission.log" 2>&1 &
fi

echo "Started map, XY goal observer, and OFFBOARD mission standby; no ARM request is issued."
echo "Logs are in $LOG."
