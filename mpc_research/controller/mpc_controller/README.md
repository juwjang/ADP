# ForzaETH bicycle MPC

Independent constrained Frenet LTV MPC with OSQP. Existing C++ PP is preserved.
Input: `/car_state/odom` (PF pose/EKF velocity), `/local_waypoints` (existing State Machine).
Output: `/drive` AckermannDriveStamped, `/mpc/diagnostics`, reference/prediction/vehicle/trace markers.
Do not run PP/TLN concurrently; experiment observers verify one publisher per ROS domain.

```bash
ros2 launch stack_master base_system_launch.xml racecar_version:=SIM pose_source:=pf rviz:=false
ros2 launch state_machine state_machine_launch.xml
ros2 launch mpc_controller mpc_launch.py speed_scale:=1.0
```

Build with `colcon build --symlink-install --packages-select mpc_controller` over the existing
ForzaETH underlay, then source the overlay. NumPy/SciPy/OSQP must be installed.
The full reproducible Docker workflow and measured limitations are in
`experiments/mpc_baseline/README.md` and `RESULTS.md`.

States are lateral/heading error, steering and speed. Inputs are steering rate and
acceleration. Steering memory is tied through state dynamics; `/initialpose` clears it
and the warm start without using the provided coordinates as control pose.
The predictor is kinematic; the simulator's dynamic tire/slip model is not reproduced.
Physical limits match SIM, with an additional conservative curvature speed envelope.
The final 5-run test completed all laps but had one measured 328ms latency outlier;
this is not a hard-real-time implementation. Live full-speed GUI robustness is not
established; the 5-lap GUI demonstration used speed_scale=0.35.

Upstream review and license reasoning: ATTRIBUTION.md. This is not an upstream source port.
