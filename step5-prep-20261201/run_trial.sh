#!/usr/bin/env bash
# Future simulation only. Start in a fresh shell/domain with the accepted base launch and fixed PF start.
set -e
arm=${1:?arm}; seed=${2:?obstacle seed}; obstacles=${3:?obstacles}; scale=${4:?scale}; out=${5:?new absolute run directory}
shift 5
: "${ROS_DOMAIN_ID:?isolated ROS domain}" "${BERLIN_BASE_LAUNCH:?path to the accepted sensor-stack launch}" "${PF_X:?}" "${PF_Y:?}" "${PF_YAW:?}"
kit=$(cd "$(dirname "$0")" && pwd)
source "$kit/setup_paths.sh" "$arm"
test -f "$BERLIN_BASE_LAUNCH"
[[ "$out" = /* ]]
mkdir "$out"
export ROS_LOG_DIR="$out/roslog" PYTHONDONTWRITEBYTECODE=1
pids=()
stop_all() {
    for ((i=${#pids[@]}-1;i>=0;i--)); do
        kill -INT -- "-${pids[i]}" 2>/dev/null || true
    done
    for t in {1..60}; do
        alive=0
        for pid in "${pids[@]}"; do kill -0 -- "-$pid" 2>/dev/null && alive=1; done
        if ((alive==0)); then break; fi
        sleep .1
    done
    for pid in "${pids[@]}"; do
        kill -TERM -- "-$pid" 2>/dev/null || true
    done
    sleep 1
    for pid in "${pids[@]}"; do kill -KILL -- "-$pid" 2>/dev/null || true; done
    wait || true
}
finish() {
    stop_all
    if [[ -f "$out/stage" ]]; then python3 -B "$kit/trial_summary.py" "$out" > "$out/trial-summary.json"; fi
}
trap finish EXIT
launch_group() {
    name=$1; shift
    setsid "$@" >"$out/$name.log" 2>&1 &
    pids+=("$!")
}
limit() {
    timeout 8 ros2 param set /speed_scaler global_limit "$1" | grep -qi successful
}
printf '%s\n' "arm=$arm" "race_seed=$seed" "obstacles=$obstacles" "scale=$scale" "domain=$ROS_DOMAIN_ID" "start=$PF_X $PF_Y $PF_YAW" "install=$adp_install" > "$out/conditions.txt"
printf '%s\n' setup_started > "$out/stage"
ros2 node list --no-daemon --spin-time 2 > "$out/domain-before.txt"
if [[ -s "$out/domain-before.txt" ]]; then echo "domain already occupied" >&2; exit 1; fi
sha256sum "$kit/configs/$arm.yaml" "$BERLIN_BASE_LAUNCH" "$adp_root/berlin/"* > "$out/inputs.sha256"
exe="$(ros2 pkg prefix adp_mppi_racer)/lib/adp_mppi_racer/mppi_racer_cpp"
sha256sum "$exe" >> "$out/inputs.sha256"
launch_group base ros2 launch "$BERLIN_BASE_LAUNCH" map_name:=berlin pose_source:=pf
for t in {1..40}; do if limit 0.0; then break; fi; sleep 1; done
limit 0.0
for t in {1..30}; do
    if timeout 4 ros2 lifecycle get /map_server | grep -q '^active'; then break; fi
    sleep 1
done
timeout 4 ros2 lifecycle get /map_server | grep '^active' > "$out/map-gate.txt"
python3 -B "$kit/pf_start.py" "$PF_X" "$PF_Y" "$PF_YAW" "$out/pf-init.json" > "$out/pf.log"
stack=$(ros2 pkg prefix --share stack_master)
launch_group tracking ros2 launch perception perception_launch.xml param_file:="$stack/config/opponent_tracker_params.yaml"
launch_group detect ros2 launch perception_cpp perception_launch.xml param_file:="$stack/config/opponent_tracker_params_cpp.yaml"
launch_group race ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:="$seed" num_obstacles:="$obstacles" plot:=false log_dir:="$out"
limit "$scale"
for t in {1..25}; do
    if grep -q 'lap 0 .* obstacles' "$out/race.log"; then break; fi
    sleep 1
done
grep -E "lap 0 .*: $obstacles obstacles" "$out/race.log" > "$out/first-placement.txt"
ros2 param dump /speed_scaler > "$out/scaler-params.yaml"
ros2 param dump /obstacle_spawner > "$out/spawner-params.yaml"
printf '%s\n' controller_preflight > "$out/stage"
status=0
python3 -B "$kit/watch_trial.py" "$arm" "$out/controller" --seed "$seed" --obstacles "$obstacles" --scale "$scale" "$@" || status=$?
stop_all
trap - EXIT
if [[ -f "$out/controller/run.json" ]]; then
    cp "$out/controller/run.json" "$out/run.json"
    if compgen -G "$out/race_result_*.json" >/dev/null; then
        python3 -B "$kit/../sim_kit/EV1_score.py" "$out" --json "$out/score.json" > "$out/score.log"
    else
        printf '%s\n' scorer_result_missing > "$out/stage"
        python3 -B "$kit/trial_summary.py" "$out" > "$out/trial-summary.json"
        exit 1
    fi
fi
printf 'supervisor_exit_%s\n' "$status" > "$out/stage"
python3 -B "$kit/trial_summary.py" "$out" > "$out/trial-summary.json"
exit "$status"
