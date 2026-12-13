# Lattice planner ROS2 package

Input: `/global_waypoints_scaled` (f110_msgs/WpntArray), `/car_state/odom` (PF pose + sensor EKF twist), `/scan`, optional sensor-supported `/perception/obstacles`, known static `/map`.

Output: `/local_waypoints` (WpntArray in map frame, x/y/yaw/curvature/reference speed), `/lattice/diagnostics` (JSON String), and RViz markers. This package never publishes `/drive` and includes no Pure Pursuit or controller switch.

The periodic Frenet reference, C2 quintic candidates, vehicle footprint/map/sensor collision checks, physical curvature/steering-rate limits, cost selection, and stop references are in `core.py`. Sensor registration and ROS message conversion are in `node.py`. Old-path suffix candidates are checked against current sensors again. Zero-speed fallback does not select a rejected moving trajectory.

Build with colcon over the existing ForzaETH Humble stack. Reproduction, exact MPC version/config selection, source/license review, actual experiment evidence and limitations are under `experiments/lattice_mpc/`. Do not run the base project's GT-dependent EKF configuration unchanged for evaluation; use the documented private runtime configuration.

```bash
ros2 launch lattice_planner_berlin lattice_launch.py
```

This starts the Planner only; it expects the documented sensor/localization/global path stack and a single existing MPC. The experiment supervisor provides the complete staged evaluation launch.
