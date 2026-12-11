#!/usr/bin/env bash
# Offline reproduction in the existing container, with an exclusive new output directory.
set -e
K=/home/misys/ADP/step5-prep-20261201
source "$K/setup_paths.sh" p2_off
O=${1:?new absolute output directory}; [[ "$O" = /* ]]; mkdir "$O"
D=$adp_root; J=$adp_prior
export PYTHONDONTWRITEBYTECODE=1 NUMBA_CACHE_DIR="$O/numba" ROS_LOG_DIR="$O/roslog"
python3 -B "$K/check_map.py" > "$O/map-check.log"
python3 -B "$K/geometry.py" "$D/berlin/global_waypoints.json" "$O/geometry" "$J" /home/misys/ADP > "$O/geometry.log"
python3 -B "$K/restore_gaps.py" /tmp/adp-gaps-Bp8axN "$O/gaps"
python3 -B "$K/prepare_configs.py" "$O/configs"
python3 -B "$K/placements.py" "$D/berlin/global_waypoints.json" "$O/placement-schedule.csv"
mkdir "$O/hairpin" "$O/parameters"
ln -s "$D/berlin/global_waypoints.json" "$O/hairpin/D:\2-2\ADP\berlin\global_waypoints.json"
( cd "$O/hairpin"
  PYTHONPATH="$J/a2/mppi/phase2:$PYTHONPATH" python3 -m pytest -q -rs -p no:cacheprovider "$J/a2/mppi/phase2/test/test_combo.py::test_hairpin" "$J/a2/mppi/phase2/test/test_combo.py::test_old_merge_byte_equivalence"
) > "$O/skip-check.log"
python3 -m pytest -q -p no:cacheprovider "$K/../sim_kit/codex_speed_scaler/test/test_scale_no_mutation.py" > "$O/scaler.log"
for spec in p1_base:default1:85 p2_off:default2:86 p1_base:p1_base:87 p2_off:p2_off:88 p2_y:p2_y:89; do
  ( IFS=: read -r arm label domain <<< "$spec"; source "$K/setup_paths.sh" "$arm"; export ROS_DOMAIN_ID=$domain
    args=()
    if [[ "$label" == "$arm" ]]; then args+=(--config "$K/configs/$arm.yaml"); fi
    python3 -B "$K/inspect_params.py" "$adp_install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp" "$O/parameters/$label.json" "${args[@]}"
  )
done
python3 -B "$K/parameter_table.py" "$J" "$O/parameters" "$O/configs/parameters.csv"
for name in cpp base race; do
    case "$name" in
      cpp) cmd=("$K/cpp_eval_launch.xml");;
      base) cmd=(stack_master base_system_launch.xml);;
      race) cmd=(race_manager race_manager_launch.xml);;
    esac
    ros2 launch "${cmd[@]}" --show-args > "$O/$name-args.log"
done
