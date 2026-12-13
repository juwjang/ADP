# Berlin MPC · Lattice research archive

This branch records the transfer of the ForzaETH MPC and Lattice research from the separate `forza_controller_project` workspace. The new ADP commit dates are the transfer dates. Historical working-tree snapshots and run manifests supply the measurement dates and code provenance. ADP's team MPPI runtime remains outside this directory.

| Path | Contents |
|---|---|
| `controller/mpc_controller/` | Independent original Frenet bicycle MPC ROS 2 package, with upstream design attribution |
| `controller/optimized_mpc/` | Earlier OSQP workspace reuse, control horizon and optional speed safety experiment |
| `controller/recovery_mpc/` | Measured Fastlap controller, including fixed CSC QP and servo speed command |
| `lattice_planner/lattice_planner_berlin/` | Berlin sensor-based `WpntArray` planner and tests |
| `configs/` | N2, L300S110 and L300S115 measured YAML snapshots |
| `tools/` | Estimated TF, LiDAR ICP odometry, prediction, clock and measured entry-point helpers |
| `docs/` | Measurement provenance and technical notes |

## ROS 2 Humble

Use a private ForzaETH workspace or disposable container with the Berlin map and installed race_stack dependencies, including `f110_msgs`, NumPy, SciPy and OSQP. The Fastlap trial used OSQP 1.1.3. Run the following from the ADP checkout with the matching ForzaETH environment already sourced.

```bash
colcon build --base-paths mpc_research --packages-select mpc_controller lattice_planner_berlin
source install/setup.bash

# With the Berlin race_stack running and its competing /drive publisher disabled
ros2 launch mpc_controller mpc_launch.py

# To replace the existing local planner, disable its /local_waypoints publisher first
ros2 launch lattice_planner_berlin lattice_launch.py
```

To inspect the recovered controller against an already running estimated-state stack, start the predictor and controller in separate shells with the same ROS environment. The upstream stack must provide `/local_waypoints` and `/car_state/odom`. Match the `use_sim_time` flags to the upstream clock. Start the controller disabled and enable only after the topic graph and fresh inputs have been checked.

```bash
export PYTHONPATH="$PWD/mpc_research/controller:$PWD/mpc_research/tools:${PYTHONPATH:-}"
python3 mpc_research/tools/state_prediction.py --ros-args --params-file "$PWD/mpc_research/configs/L300S110.yaml" -p use_sim_time:=true
# Separate shell with the same PYTHONPATH
python3 mpc_research/tools/controller_entry.py recovery_mpc.node --headless-markers --ros-args \
  --params-file "$PWD/mpc_research/configs/L300S110.yaml" -p enabled:=false \
  -p use_sim_time:=true -r /car_state/odom:=/lapmin/predicted_odom
ros2 param set /mpc_controller enabled true
```

The commands load components into an existing stack. The complete historical scoring setup, including the private overlay, wrappers, map hashes, and exact launch argv, is in the MPC workspace at `experiments/mpc_fastlap/commands.md` and each run's `conditions.json` / `attempt_01/commands.json`. L300S115 records a fast valid lap in a run that subsequently collided. L300S110 completed 10 laps in one seed6102 trial and collided under seed9329.

## Tests

```bash
export PYTHONPATH="$PWD/mpc_research/controller/mpc_controller:$PWD/mpc_research/lattice_planner/lattice_planner_berlin:$PWD/mpc_research/tools:${PYTHONPATH:-}"
python3 -m pytest -q mpc_research/controller/mpc_controller/test
python3 -m pytest -q mpc_research/lattice_planner/lattice_planner_berlin/test
python3 -m pytest -q mpc_research/tests
```
