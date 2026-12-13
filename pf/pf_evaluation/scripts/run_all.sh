#!/bin/bash
# Runs the full PF evaluation. Needs base_system (pose_source:=pf) and
# head_to_head running, race_manager NOT running (no obstacles, no auto reset).
# Results go to $OUT (default ~/shared_dir/pf_eval).
source /opt/ros/humble/setup.bash
source ~/forza_ws/race_stack/install/setup.bash
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${OUT:-~/shared_dir/pf_eval}
CFG=~/forza_ws/race_stack/install/particle_filter/share/particle_filter/config/localize.yaml
mkdir -p "$OUT/traces"
rm -f "$OUT"/conv.csv "$OUT"/err.csv

start_pf() {   # $1 label, rest: extra ros args
  local label=$1; shift
  pkill -f lib/particle_filter/particle_filter; sleep 2
  ros2 run particle_filter particle_filter --ros-args -r __node:=particle_filter \
    -r /initialpose:=/pf/initialpose --params-file "$CFG" "$@" > "$OUT/pf_$label.log" 2>&1 &
  for i in $(seq 1 120); do
    grep -q "waiting on messages" "$OUT/pf_$label.log" && break; sleep 1
  done
  sleep 2
}

run_config() {  # $1 label, rest: PF params
  local label=$1; shift
  echo "=== config $label"
  start_pf "$label" "$@"
  # convergence: offset [m] x direction [deg] (0 = ahead, 90 = left, -90 = right), heading offset
  for off in 0.0 0.3 0.5 1.0; do
    for dir in 0 90 -90; do
      python3 "$HERE/pf_eval.py" conv --label "$label" --offset $off --dir $dir --yaw 0 \
        --out "$OUT/conv.csv" --trace "$OUT/traces/conv_${label}_${off}_${dir}.csv"
    done
  done
  for dir in 0 90 -90; do
    python3 "$HERE/pf_eval.py" conv --label "$label" --offset 0.5 --dir $dir --yaw 15 \
      --out "$OUT/conv.csv" --trace "$OUT/traces/conv_${label}_0.5y15_${dir}.csv"
  done
  # tracking error while driving
  for spd in 0.3 0.5 0.7; do
    python3 "$HERE/pf_eval.py" err --label "$label" --speed $spd --duration 60 \
      --out "$OUT/err.csv" --trace "$OUT/traces/err_${label}_${spd}.csv"
  done
  ps -o %cpu= -p "$(pgrep -f lib/particle_filter/particle_filter | head -1)" > "$OUT/cpu_$label.txt"
}

run_config default -p max_particles:=3000 -p range_method:=rm
run_config lite    -p max_particles:=1000 -p range_method:=glt

# leave a normally wired PF behind (settings from localize.yaml)
pkill -f lib/particle_filter/particle_filter; sleep 2
nohup ros2 run particle_filter particle_filter --ros-args -r __node:=particle_filter \
  --params-file "$CFG" > "$OUT/pf_after.log" 2>&1 &
sleep 8
ros2 topic pub --once -w 2 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: map}, pose: {pose: {position: {x: 6.009, y: -11.030}, orientation: {z: -0.7554, w: 0.6553}}}}" > /dev/null
ros2 param set /speed_scaler global_limit 0.5 > /dev/null
echo "=== done"
