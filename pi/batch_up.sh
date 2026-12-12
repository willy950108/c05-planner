#!/bin/bash
# batch_up.sh N G M : record bag runN<G><e|m>_* ; G = params group (p039_G.yaml), M = explore | map
N=$1; G=${2:-A}; M=${3:-explore}
P=/root/ros2_ws/c05_ours/p0313_$G.yaml; [ -f $HOME/ros2_ws/c05_ours/p0313_$G.yaml ] || P=/root/ros2_ws/c05_ours/p0312_$G.yaml; [ -f $HOME/ros2_ws/c05_ours/p0312_$G.yaml ] || P=/root/ros2_ws/c05_ours/p0311_$G.yaml; [ -f ${P/root/home/tb3aerc} ] || P=/root/ros2_ws/c05_ours/p0310_$G.yaml; [ -f ${P/root/home/tb3aerc} ] || P=/root/ros2_ws/c05_ours/p039_$G.yaml; export C05_PARAMS=$P
if [ "$M" = select ]; then MARGS="--select --line"; T=s; elif [ "$M" = map ]; then MARGS="--line"; T=m; else MARGS="--explore --line"; T=e; fi
echo "group $G mode $M params $C05_PARAMS"
docker exec humble bash -c "cd /root/ros2_ws/c05_ours/bags; source /opt/ros/humble/setup.bash; nohup timeout -s INT 900 ros2 bag record -o run${N}${G}${T}_\$(date +%H%M%S) /odom /cmd_vel /c05/v5/cmd_vel /c05/planner_status /c05/observations /c05/v5/guard /sensor_state /battery_state > /tmp/c05_ours_bag.log 2>&1 &"
setsid nohup ~/ros2_ws/c05_ours/up.sh right $MARGS --torque > /tmp/c05_up.log 2>&1 < /dev/null &
for i in $(seq 1 180); do grep -q "READY\|MISSING\|did not\|running; stop\|CAMERA SLOW\|BELOW" /tmp/c05_up.log && break; sleep 1; done
grep -E "ARMED|battery|torque|READY|MISSING|did not|CAMERA|BELOW" /tmp/c05_up.log
