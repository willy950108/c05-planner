#!/bin/bash
# C05_OURS speed switch (takes effect at the next up.sh):  speed_mode.sh normal | fast | fast26
#   normal : Guard 0.18 / 1.0,  planner preset normal (as in runs up to 55)
#   fast   : Guard 0.22 / 2.7,  planner preset fast (0.22; turn: explore 2.7, map 2.0 from p0313 yaml)
#   fast26 : Guard 0.26 / 2.7 (wheel 0.26, relaxed in run_guard.py only), preset fast_cruise (0.22, long straights 0.26)
O=$HOME/ros2_ws/c05_ours
case "$1" in
  normal) S=0.18; T=1.0; W=""; P=normal ;;
  fast)   S=0.22; T=2.7; W=""; P=fast ;;
  fast26) S=0.26; T=2.7; W=0.26; P=fast_cruise ;;
  *) echo "usage: $0 normal|fast|fast26"; echo "now: preset $(cat $O/speed_preset 2>/dev/null)"; grep -E '"speed_mps"|"turn_rps"|"wheel_speed_limit_mps"' $O/guard/profile.json; exit 1 ;;
esac
python3 - "$S" "$T" "$W" <<'EOF'
import json, sys
p = "/home/tb3aerc/ros2_ws/c05_ours/guard/profile.json"
d = json.load(open(p))
d["speed_mps"], d["turn_rps"] = float(sys.argv[1]), float(sys.argv[2])
if sys.argv[3]:
    d["wheel_speed_limit_mps"] = float(sys.argv[3])
else:
    d.pop("wheel_speed_limit_mps", None)
json.dump(d, open(p, "w"), indent=2)
print("guard", d["speed_mps"], d["turn_rps"], d.get("wheel_speed_limit_mps", "0.22 (default)"))
EOF
echo $P > $O/speed_preset
echo "planner preset $P (restart up.sh to apply)"
