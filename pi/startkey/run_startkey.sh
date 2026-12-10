#!/bin/bash
# Run on the Pi host (not inside docker). Holds a logind handle-power-key inhibitor so the
# power button can never power the Pi off while this runs, and runs startkey.py in the
# `humble` container where ROS 2 lives. Extra args are passed through, e.g.:
#   ~/ros2_ws/c05_ours/startkey/run_startkey.sh --restart-data right
#   ~/ros2_ws/c05_ours/startkey/run_startkey.sh --dry-run
exec systemd-inhibit --what=handle-power-key --who=c05_startkey --why="C05 start button" --mode=block \
  docker exec -i humble bash -c 'source /opt/ros/humble/setup.bash; exec python3 -u /root/ros2_ws/c05_ours/startkey/startkey.py "$@"' _ "$@"
