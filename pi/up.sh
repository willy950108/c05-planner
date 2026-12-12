#!/bin/bash
# C05 bring-up with OUR files only (never edits team code). Run on the Pi host:
#   ~/ros2_ws/c05_ours/up.sh [left|right] [--no-ir] [--torque] [--dry]
# 1. starts base / RealSense / IR if they are not already running
# 2. swaps the stock Guard for the team Guard code with OUR profile copy (turn 1.0 rad/s, 0.18 m/s)
# 3. NCNN YOLO vision -> waits for /c05/observations
# 4. planner (photo mode automatically if ~/ros2_ws/c05_ours/bottles_prior.json exists, else explore) v0.2.1 (pre-computes route -> ARMED)
# 5. power-button start key (tap = start, hold 2 s = restart)
# Ctrl+C: torque off, stop everything we started, put the stock Guard back.
#   --select  : v0.3.13 competition: plans/plan1..N -> explore -> stable chosen with the button before start
#               (hold 1.5-4 s = next mode; light/buzzer: N blinks = plan N, long = explore, fast = stable)
#   --explore : ignore the photo (no bottles_prior), planner finds bottles itself
#   (IR is OFF by default since 12/10, sensors being removed; --ir turns it back on)
#   --no-ir  : Guard ignores the IR sensors (black lines never latch it); planner told ir_safe=false.
#              The planner still reads the real IR for pose correction.
#   --torque : turn motor torque on once ARMED. Without it the robot cannot move.
#   --dry    : planner commands go to /c05_ours/dry_cmd instead of the Guard (robot never moves).
set -u
SIDE=left; TORQUE=0; DRY=0; NOIR=1; LINE=false; FORCE=0; PMODE=auto; SELECT=0; BATT_WARN=11.4; BATT_BLOCK=11.2
for a in "$@"; do case $a in left|right) SIDE=$a;; --torque) TORQUE=1;; --dry) DRY=1;; --no-ir) NOIR=1;; --ir) NOIR=0;; --line) LINE=true;; --force) FORCE=1;; --explore) PMODE=explore;; --select) SELECT=1;; esac; done
C=humble
OURS=/root/ros2_ws/c05_ours
TRIAL=/root/ros2_ws/c05-diamond-trial-09b6a3bc53
TEAM=/root/C05-V6-fast-prepared-20261206
STOCK_GUARD="python3 -B -m mission.v5_robot_guard --profile $TEAM/mission/config/v6_preview_profile.json"
V_MAX=0.18; W_MAX=1.0          # must not exceed guard/profile.json speed_mps / turn_rps
ROS='source /opt/ros/humble/setup.bash'
in_c() { docker exec $C bash -c "$ROS; $1"; }
bg_c() { docker exec -d $C bash -c "$ROS; $1"; }
say() { echo "[$(date +%H:%M:%S)] $*"; }
alive() { in_c "timeout ${2:-8} ros2 topic echo --once $1 --no-arr >/dev/null 2>&1"; }

cleanup() {
  trap - INT TERM
  say "stopping"
  in_c "timeout 5 ros2 service call /motor_power std_srvs/srv/SetBool '{data: false}'" >/dev/null 2>&1 && say "torque OFF"
  pkill -f c05_ours_keepalive 2>/dev/null   # closes the start key's stdin -> it releases the button
  docker exec $C pkill -INT -f "c05_planner/lib/c05_planner/planner" 2>/dev/null
  docker exec $C pkill -INT -f "$OURS/vision/run_vision.py" 2>/dev/null
  docker exec $C pkill -TERM -f "$OURS/guard/run_guard.py" 2>/dev/null
  docker exec $C pkill -TERM -f "$OURS/guard/ir_white.py" 2>/dev/null
  sleep 2
  if ! docker exec $C pgrep -f "mission.v5_robot_guard" >/dev/null; then
    bg_c "cd $TEAM && exec $STOCK_GUARD > /tmp/c05_stock_guard_restored.log 2>&1" && say "stock Guard restored"
  fi
  exit 0
}
trap cleanup INT TERM

# 0a. container (after a power cut it is stopped and has no restart policy)
if [ "$(docker inspect -f '{{.State.Running}}' $C 2>/dev/null)" != "true" ]; then
  docker start $C >/dev/null && say "container $C started"; sleep 3
fi

# 0. refuse if the team's race stack is running (it owns /c05/start and swaps Guards itself)
if docker exec $C pgrep -f "operator_run|c05.live drive|c05_motion" >/dev/null; then
  say "team race program is running; stop it first"; exit 1; fi

# 1. base / camera / IR (same commands the team uses)
alive /odom 5 || { bg_c "ros2 launch $TEAM/launch/tb3_burger_no_lidar.launch.py > /tmp/c05_base.log 2>&1"; say "starting base"; }
alive /camera/camera/color/image_raw 5 || { bg_c "ros2 launch realsense2_camera rs_launch.py enable_sync:=true align_depth.enable:=true rgb_camera.color_profile:=424x240x15 depth_module.depth_profile:=424x240x15 initial_reset:=true > /tmp/c05_camera.log 2>&1"; say "starting camera"; }
[ $NOIR = 1 ] || alive /c05/ir_sensors 5 || { bg_c "source /root/c05_ir_ws/install/setup.bash; ros2 run c05_ir ir_sensor_node > /tmp/c05_ir.log 2>&1"; say "starting IR"; }
TOPICS="/odom /camera/camera/color/image_raw"; [ $NOIR = 1 ] || TOPICS="$TOPICS /c05/ir_sensors"
for t in $TOPICS; do
  for i in $(seq 1 20); do alive $t 3 && { say "ok $t"; break; }; [ $i = 20 ] && { say "MISSING $t"; exit 1; }; sleep 1; done
done

# 1b. camera health check (C05_OURS): frame rate must be >= CAM_MIN_HZ, else restart the camera (max 2 tries)
CAM_MIN_HZ=${CAM_MIN_HZ:-12}
CAMLAUNCH="ros2 launch realsense2_camera rs_launch.py enable_sync:=true align_depth.enable:=true rgb_camera.color_profile:=424x240x15 depth_module.depth_profile:=424x240x15 initial_reset:=true > /tmp/c05_camera.log 2>&1"
camhz() { in_c "timeout 7 ros2 topic hz /camera/camera/color/image_raw 2>/dev/null | grep 'average rate' | tail -1 | awk '{print \$3}'"; }
for try in 0 1 2; do
  HZ=$(camhz); HZ=${HZ:-0}
  if awk "BEGIN{exit !($HZ >= $CAM_MIN_HZ)}"; then say "camera ok ${HZ} Hz"; break; fi
  [ $try = 2 ] && { say "CAMERA SLOW ${HZ} Hz after 2 restarts - not arming. Power-cycle the robot and try again."; exit 1; }
  say "camera slow (${HZ} Hz < ${CAM_MIN_HZ}), restarting camera (try $((try+1))/2)"
  docker exec $C pkill -INT -f realsense2_camera 2>/dev/null; sleep 4
  docker exec $C pkill -KILL -f realsense2_camera 2>/dev/null; sleep 1
  bg_c "$CAMLAUNCH"
  for i in $(seq 1 40); do alive /camera/camera/color/image_raw 3 && break; sleep 1; done
done

# 2. Guard: team code, our profile (turn 1.5)
docker exec $C pkill -TERM -f "mission.v5_robot_guard --profile $TEAM/mission/config/v6_preview_profile.json" 2>/dev/null && sleep 2
GARGS=""
if [ $NOIR = 1 ]; then bg_c "exec chrt -f 30 python3 $OURS/guard/ir_white.py > /tmp/c05_ours_irwhite.log 2>&1"; GARGS="--no-ir"; fi
docker exec $C pgrep -f "$OURS/guard/run_guard.py" >/dev/null || bg_c "exec chrt -f 20 python3 -B $OURS/guard/run_guard.py $GARGS > /tmp/c05_ours_guard.log 2>&1"
for i in $(seq 1 15); do
  if in_c "timeout 3 ros2 topic echo --once /c05/v5/guard --field data 2>/dev/null | grep -q '\"ready\": true'"; then
    say "ok Guard (turn 1.0$([ $NOIR = 1 ] && echo ', IR ignored'))"; break; fi
  [ $i = 15 ] && { say "Guard did not come up"; docker exec $C tail -3 /tmp/c05_ours_guard.log; cleanup; }
  sleep 1
done

# 3. vision (NCNN 416, 3 threads)
docker exec $C pgrep -f "$OURS/vision/run_vision.py" >/dev/null || \
  bg_c "cd $TRIAL; exec .venv/bin/python -u $OURS/vision/run_vision.py --config $OURS/vision/settings_ncnn.json --threads 3 > /tmp/c05_ours_vision.log 2>&1"
for i in $(seq 1 30); do
  in_c "timeout 3 ros2 topic echo --once /c05/observations >/dev/null 2>&1" && { say "ok /c05/observations (YOLO NCNN)"; break; }
  [ $i = 30 ] && { say "vision did not come up"; cleanup; }
  sleep 1
done

# 4. planner (photo mode automatically if ~/ros2_ws/c05_ours/bottles_prior.json exists, else explore)
CMD=/c05/v5/cmd_vel; [ $DRY = 1 ] && CMD=/c05_ours/dry_cmd
IRSAFE=true; IRCOR=true; [ $NOIR = 1 ] && { IRSAFE=false; IRCOR=false; }
if [ $SELECT = 1 ]; then
  printf "SIDE=%s\nCMD=%s\nV_MAX=%s\nW_MAX=%s\nIRSAFE=%s\nIRCOR=%s\nLINE=%s\n" $SIDE $CMD $V_MAX $W_MAX $IRSAFE $IRCOR $LINE | docker exec -i $C bash -c "cat > /tmp/c05_planner_env"
  docker exec $C rm -f /tmp/c05_mode
  R=$(docker exec $C bash $OURS/run_planner.sh first)
  say "$R"
  echo "$R" | grep -q ARMED || { say "planner did not reach ARMED"; docker exec $C tail -5 /tmp/c05_ours_planner.log; cleanup; }
else
docker exec $C rm -f /tmp/c05_ours_planner.log
bg_c "source $OURS/ws/install/setup.bash; exec ros2 run c05_planner planner --ros-args -p start:=$SIDE -p cmd_topic:=$CMD -p v_max:=$V_MAX -p w_max:=$W_MAX -p ir_safe:=$IRSAFE -p ir_correct:=$IRCOR -p mode:=$PMODE $([ $PMODE = auto ] && echo -p prior_file:=$OURS/bottles_prior.json) -p line_calib_file:=$OURS/line_calib.json -p line_correct:=$LINE -p run_log_dir:=$OURS/runs --params-file ${C05_PARAMS:-$OURS/planner_params.yaml} $([ -f $HOME/ros2_ws/c05_ours/field_ours.json ] && echo -p field_file:=$OURS/field_ours.json) > /tmp/c05_ours_planner.log 2>&1"
for i in $(seq 1 30); do
  if docker exec $C grep -q "ARMED" /tmp/c05_ours_planner.log 2>/dev/null; then
    say "$(docker exec $C grep ARMED /tmp/c05_ours_planner.log | tail -1 | sed 's/.*\]: //')"; break; fi
  [ $i = 30 ] && { say "planner did not reach ARMED"; docker exec $C tail -5 /tmp/c05_ours_planner.log; cleanup; }
  sleep 1
done

fi

# 4b. battery check (runs so far: scores drop below ~11.2 V). Logged to runs/battery.log.
BATT=$(in_c "timeout 5 ros2 topic echo --once /battery_state --field voltage" 2>/dev/null | head -1 | cut -c1-5)
echo "$(date '+%F %T') side=$SIDE v=$V_MAX w=$W_MAX ir=$([ $NOIR = 1 ] && echo off || echo on) battery=$BATT" >> $HOME/ros2_ws/c05_ours/runs/battery.log
if [ -z "$BATT" ]; then say "battery: no reading"
elif awk "BEGIN{exit !($BATT < $BATT_BLOCK)}"; then
  say "battery ${BATT} V is BELOW ${BATT_BLOCK} V: change the battery (torque stays off; add --force to override)"
  [ $FORCE = 1 ] || TORQUE=0
elif awk "BEGIN{exit !($BATT < $BATT_WARN)}"; then say "battery ${BATT} V: LOW (under ${BATT_WARN} V), change soon"
else say "battery ${BATT} V ok"; fi

# 5. torque
if [ $TORQUE = 1 ]; then
  in_c "timeout 5 ros2 service call /motor_power std_srvs/srv/SetBool '{data: true}'" >/dev/null && say "torque ON"
else say "torque OFF (add --torque to drive)"; fi

# 6. start key (until Ctrl+C)
say "READY: tap the power button = start, hold 2 s = restart$([ $SELECT = 1 ] && echo ', before start hold 1.5-4 s = next mode'). Ctrl+C = stop all."
bash -c "exec -a c05_ours_keepalive sleep infinity" | ~/ros2_ws/c05_ours/startkey/run_startkey.sh $([ $SELECT = 1 ] && echo --select) &
wait
cleanup
