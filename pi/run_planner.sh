#!/bin/bash
# C05_OURS v0.3.13 D: (re)start the planner in one competition mode. Runs INSIDE the container.
#   run_planner.sh first | next | current | plan2 | explore | stable
# Modes, in button order: plans/plan1.json, plan2.json, ... -> explore -> stable (v0.3.12 J) -> plan1
#   planN   : v0.3.13 map mode, params p0313_J.yaml, prior plans/planN.json
#   explore : v0.3.13 explore,  params p0313_I0.yaml
#   stable  : v0.3.12 (ws_stable), params p0312_J.yaml, prior plans/plan1.json
#   stable_explore : v0.3.12 (ws_stable) explore, params p0311_I0.yaml (best explore runs)
# up.sh --select writes /tmp/c05_planner_env (side, speeds, cmd topic) and calls "first".
# Prints one line: "MODE <name> <index 1..> <count> ARMED|FAILED".
OURS=/root/ros2_ws/c05_ours
source /tmp/c05_planner_env || { echo "MODE ? 0 0 FAILED (no /tmp/c05_planner_env: start with up.sh --select)"; exit 1; }
source /opt/ros/humble/setup.bash
MODES=($(ls $OURS/plans/ 2>/dev/null | grep -E '^plan[0-9]+\.json$' | sort -V | sed 's/\.json$//') explore stable stable_explore)
# v0.3.14-speed: normal | cruise | fast | fast_cruise (file ~/ros2_ws/c05_ours/speed_preset; v0.3.13 modes only)
PRESET=$(cat $OURS/speed_preset 2>/dev/null | tr -d "[:space:]"); PRESET=${PRESET:-normal}
N=${#MODES[@]}
CUR=$(cat /tmp/c05_mode 2>/dev/null)
idx_of() { local k; for k in "${!MODES[@]}"; do [ "${MODES[$k]}" = "$1" ] && { echo $k; return; }; done; echo -1; }
case "${1:-current}" in
  first) I=0 ;;
  next) I=$(idx_of "$CUR"); I=$(( (I + 1) % N )) ;;
  current) I=$(idx_of "$CUR"); [ $I -lt 0 ] && I=0 ;;
  *) I=$(idx_of "$1"); [ $I -lt 0 ] && { echo "MODE $1 0 $N FAILED (unknown mode; have: ${MODES[*]})"; exit 1; } ;;
esac
M=${MODES[$I]}
WS=$OURS/ws; PF=$OURS/p0313_J.yaml; PMODE=auto; PRIOR=$OURS/plans/$M.json
FIRST_PLAN=$OURS/plans/${MODES[0]}.json; [ -f "$FIRST_PLAN" ] || FIRST_PLAN=$OURS/bottles_prior.json
case $M in
  explore) PF=$OURS/p0313_I0.yaml; PMODE=explore; PRIOR="" ;;
  stable)  WS=$OURS/ws_stable; PF=$OURS/p0312_J.yaml; PRIOR=$FIRST_PLAN; PRESET=normal ;;
  stable_explore) WS=$OURS/ws_stable; PF=$OURS/p0311_I0.yaml; PMODE=explore; PRIOR=""; PRESET=normal ;;
esac
# stop the running planner (either version)
pkill -INT -f "c05_planner/lib/c05_planner/planner" 2>/dev/null
for i in $(seq 1 30); do pgrep -f "c05_planner/lib/c05_planner/planner" >/dev/null || break; sleep 0.2; done
pkill -KILL -f "c05_planner/lib/c05_planner/planner" 2>/dev/null
rm -f /tmp/c05_ours_planner.log
ARGS="-p start:=$SIDE -p cmd_topic:=$CMD -p v_max:=$V_MAX -p w_max:=$W_MAX -p ir_safe:=$IRSAFE -p ir_correct:=$IRCOR"
[ "$WS" = "$OURS/ws" ] && ARGS="$ARGS -p speed_preset:=$PRESET"
ARGS="$ARGS -p mode:=$PMODE -p line_calib_file:=$OURS/line_calib.json -p line_correct:=$LINE -p run_log_dir:=$OURS/runs"
[ -n "$PRIOR" ] && ARGS="$ARGS -p prior_file:=$PRIOR"
[ -f $OURS/field_ours.json ] && ARGS="$ARGS -p field_file:=$OURS/field_ours.json"
setsid nohup bash -c "source /opt/ros/humble/setup.bash; source $WS/install/setup.bash; exec ros2 run c05_planner planner --ros-args $ARGS --params-file $PF" \
  > /tmp/c05_ours_planner.log 2>&1 < /dev/null &
echo $M > /tmp/c05_mode
for i in $(seq 1 60); do
  if grep -q ARMED /tmp/c05_ours_planner.log 2>/dev/null; then
    echo "MODE $M $((I + 1)) $N ARMED speed=$PRESET $(grep ARMED /tmp/c05_ours_planner.log | tail -1 | sed 's/.*\]: //')"; exit 0; fi
  sleep 0.5
done
echo "MODE $M $((I + 1)) $N FAILED (no ARMED in 30 s)"; tail -3 /tmp/c05_ours_planner.log; exit 1
