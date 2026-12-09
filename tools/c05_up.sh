#!/usr/bin/env bash
# C05 bring-up inside the `humble` container, then the new planner.
# Run on the Pi host:  ./c05_up.sh left      (or right)
# DRAFT: base / camera / IR / Guard commands copied from the robot inventory
# (robot-code-analysis.md 2.1). The vision start command still has to be
# confirmed on the robot (it is started by operator_run.py today).
set -u
SIDE=${1:-left}
C=humble
SETUP='source /opt/ros/humble/setup.bash; source /root/ros2_ws/install/setup.bash'
run() { docker exec -d $C bash -lc "$SETUP; $1 > /tmp/c05_$2.log 2>&1"; }

run "ros2 launch /root/C05-V6-fast-prepared-20261206/launch/tb3_burger_no_lidar.launch.py" base
run "ros2 launch realsense2_camera rs_launch.py enable_sync:=true align_depth.enable:=true rgb_camera.color_profile:=424x240x15 depth_module.depth_profile:=424x240x15 initial_reset:=true" camera
run "ros2 run c05_ir ir_sensor_node" ir
run "cd /root/C05-V6-fast-prepared-20261206 && python3 -m mission.v5_robot_guard --profile mission/config/v6_preview_profile.json" guard
# TODO confirm on the robot: start YOLO vision alone (publishes /c05/observations)
# run "cd /root/ros2_ws/c05-diamond-trial-09b6a3bc53 && python3 -m c05.vision --settings settings.b3.json" vision

echo "waiting for /odom, /c05/observations, /c05/ir_sensors ..."
for t in /odom /c05/observations /c05/ir_sensors; do
  docker exec $C bash -lc "$SETUP; timeout 30 ros2 topic echo --once $t > /dev/null" \
    && echo "  ok $t" || echo "  MISSING $t"
done
# planner reads the photo file (if any) and pre-computes the route, then waits (LED solid)
run "ros2 launch c05_planner c05_planner.launch.py start:=$SIDE" planner
echo "planner started; press the button (or: ros2 service call /c05/start std_srvs/srv/Trigger)"
