# Source in a fresh bash shell (misys). Only selects packages and a Step 5 map view.
adp_root=/home/misys/shared_dir/adp-step5-prep-20261201
adp_prior=/home/misys/shared_dir/adp-joint-20261201
adp_kit=/home/misys/ADP/step5-prep-20261201
case "${1:-}" in
  p1_base) adp_install="$adp_root/install1" ;;
  p2_off|p2_y) adp_install="${ADP_P2_INSTALL:-$adp_prior/evidence/ros/install}" ;;
  *) echo 'expected p1_base, p2_off or p2_y' >&2; return 2 ;;
esac
source /opt/ros/humble/setup.bash || return
source /home/misys/f1tenth_ws/install/setup.bash || return
source /home/misys/forza_ws/race_stack/install/setup.bash || return
source "$adp_install/local_setup.bash" || return
export AMENT_PREFIX_PATH="$adp_root/map-view/install/stack_master:$AMENT_PREFIX_PATH"
export PYTHONPATH="/home/misys/ADP/sim_kit/codex_speed_scaler:${PYTHONPATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
