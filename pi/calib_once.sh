#!/bin/bash
# One calibration placement: call /c05/calibrate_lines, keep a numbered copy.
O=$HOME/ros2_ws/c05_ours
mkdir -p $O/calib_lines
N=$(ls $O/calib_lines/calib_*.json 2>/dev/null | wc -l); N=$((N+1))
docker exec humble bash -c "source /opt/ros/humble/setup.bash; timeout 20 ros2 service call /c05/calibrate_lines std_srvs/srv/Trigger" | tail -2
if [ -f $O/line_calib.json ] && [ $O/line_calib.json -nt $O/calib_lines/.last ]; then
  cp $O/line_calib.json $O/calib_lines/calib_$N.json; touch $O/calib_lines/.last
  echo "saved placement $N"
fi
docker exec -i humble python3 - <<'EOF'
import json,glob,math,statistics as st
fs=sorted(glob.glob("/root/ros2_ws/c05_ours/calib_lines/calib_*.json"))
rows=[json.load(open(f)) for f in fs]
for f,r in zip(fs,rows):
    b=r["bias"]; print("%s dx=%+.1fcm dy=%+.1fcm dyaw=%+.2fdeg residual %.1fcm frames %d"%(f.split("/")[-1],b[0]*100,b[1]*100,math.degrees(b[2]),r["residual_m"]*100,r["frames"]))
if len(rows)>=2:
    for i,n in ((0,"dx cm"),(1,"dy cm"),(2,"dyaw deg")):
        v=[r["bias"][i]*(100 if i<2 else 180/math.pi) for r in rows]
        print("%-8s mean %+.2f  sd %.2f  range %.2f"%(n,st.mean(v),st.stdev(v),max(v)-min(v)))
EOF
