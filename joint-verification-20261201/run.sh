#!/usr/bin/env bash
# Run inside adp_cpp_dev as misys, with the original four detached worktrees present.
set -euo pipefail
export BASE=/home/misys/shared_dir/adp-joint-20261201
export S="$(cd "$(dirname "$0")" && pwd)"
export OUT="${1:?supply a new absolute directory for all evidence}"
[[ "$OUT" == /* ]]
mkdir "$OUT"
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_CACHE_DIR="$OUT/numba"
export REF="${REF:-/tmp/adp-off-eNM27s}"
mkdir "$OUT/official-reference"
cp -a "$REF"/{collect.py,compare.py,capture.hpp,REPRODUCE.txt,inputs.sha256,baseline} "$OUT/official-reference/"
for n in 1 2; do
  bash "$S/release.sh" "$n" > "$OUT/release$n.log" 2>&1
  bash "$S/official.sh" "$n" > "$OUT/official$n.log" 2>&1
done
python3 -B "$REF/compare.py" "$OUT/official1" "$OUT/official2" > "$OUT/official-fresh-comparison.log"
python3 -B "$BASE/b2/c++2/cpp/test/phase2_joint.py" "$BASE/a2" "$OUT/trace1/phase2_trace" "$OUT/trace2/phase2_trace" "$OUT/joint" > "$OUT/joint.log" 2>&1
python3 -B "$S/strict.py" "$OUT/joint" "$OUT/strict.json" > "$OUT/strict.log"
python3 -B "$S/extra.py" > "$OUT/observer-build.log" 2>&1
w="$OUT/observer-build"
python3 -B "$w/observed.py" "$BASE/a2" "$w/observed1" "$w/observed2" "$OUT/extra" > "$OUT/observer-run.log" 2>&1
python3 -B "$S/strict.py" "$OUT/extra" "$OUT/extra-strict.json" > "$OUT/observer-strict.log"
python3 -B "$S/side.py" > "$OUT/side.log" 2>&1
python3 -B "$S/cross.py" > "$OUT/cross.log" 2>&1
python3 -B "$S/core_probe.py" > "$OUT/core-probe.log" 2>&1
bash "$S/ros.sh" > "$OUT/ros-build-smoke.log" 2>&1
python3 -B "$S/ros_params.py"
cd "$OUT/ros"
set +u
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
source install/setup.bash
set -u
export ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$PWD/logs"
for mode in off y; do
  domain=84
  if [[ $mode == y ]]; then domain=85; fi
  ROS_DOMAIN_ID=$domain python3 -B "params-$mode/test/smoke.py" "$mode" > "params-$mode/smoke.log" 2>&1
done
python3 -B "$S/audit.py" > "$OUT/audit.log" 2>&1
(cd "$S" && python3 -B -c 'from strict import selftest; selftest()') > "$OUT/comparator-boundaries.log"
bash "$S/hashes.sh"
