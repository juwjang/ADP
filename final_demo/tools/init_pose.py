# init_pose 도구는 양철명 담당
"""Set the PF start pose like RViz 2D Pose Estimate and wait until the PF estimate settles there.

usage: python3 init_pose.py            # start pose = the pose the simulator itself started the car at
       python3 init_pose.py X Y YAW    # or a pose given by the operator (same as clicking 2D Pose Estimate)

Where the start pose comes from (no track coordinates are written in this package):
  1. the running simulator node /bridge, parameters sx, sy, stheta (what f1tenth_gym_ros actually uses);
  2. if /bridge does not answer, the file it reads: <stack_master share>/config/SIM/sim.yaml (bridge.ros__parameters).
The file is only read, never written.

Publishes /initialpose (frame map) and checks only the PF output /pf/viz/inferred_pose (no ground truth):
success when the PF pose stays within 0.1 m and 0.05 rad of the sent pose for 2 s. Up to 5 sends.
Before the first send it waits until the PF is publishing and both the simulator and the PF listen to /initialpose.
"""
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def start_from_bridge(node, timeout=10.0):
    cli = node.create_client(GetParameters, '/bridge/get_parameters')
    if not cli.wait_for_service(timeout_sec=timeout):
        return None
    req = GetParameters.Request()
    req.names = ['sx', 'sy', 'stheta']
    fut = cli.call_async(req)
    end = time.time() + timeout
    while time.time() < end and not fut.done():
        rclpy.spin_once(node, timeout_sec=0.1)
    if not fut.done() or fut.result() is None or len(fut.result().values) != 3:
        return None
    vals = []
    for v in fut.result().values:
        if v.type == 3:      # PARAMETER_DOUBLE
            vals.append(v.double_value)
        elif v.type == 2:    # PARAMETER_INTEGER
            vals.append(float(v.integer_value))
        else:
            return None
    return tuple(vals)


def start_from_sim_yaml():
    from ament_index_python.packages import get_package_share_directory
    path = os.path.join(get_package_share_directory('stack_master'), 'config', 'SIM', 'sim.yaml')
    with open(path) as f:
        p = yaml.safe_load(f)['bridge']['ros__parameters']
    return float(p['sx']), float(p['sy']), float(p['stheta']), path


def main():
    rclpy.init()
    node = Node('adp_init_pose')
    if len(sys.argv) >= 4:
        x, y, yaw = map(float, sys.argv[1:4])
        print('START pose from operator: %.3f %.3f %.3f' % (x, y, yaw))
    else:
        got = start_from_bridge(node)
        if got is not None:
            x, y, yaw = got
            print('START pose from /bridge parameters sx sy stheta: %.3f %.3f %.3f' % (x, y, yaw))
        else:
            x, y, yaw, path = start_from_sim_yaml()
            print('START pose from %s: %.3f %.3f %.3f' % (path, x, y, yaw))

    pos_tol, yaw_tol, hold, wait, retries = 0.1, 0.05, 2.0, 1.0, 4
    last = {}
    node.create_subscription(
        PoseStamped, '/pf/viz/inferred_pose',
        lambda m: last.update(pf=(m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation), time.time())), 10)
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)

    # Readiness: the PF must be publishing, and both listeners (simulator, PF) must be matched.
    end = time.time() + 30
    while time.time() < end and ('pf' not in last or pub.get_subscription_count() < 2):
        rclpy.spin_once(node, timeout_sec=0.1)
    print('READY pf_seen=%s initialpose_subscribers=%d' % ('pf' in last, pub.get_subscription_count()))

    def err():
        if 'pf' not in last or time.time() - last['pf'][3] > 0.3:
            return None
        p = last['pf']
        return math.hypot(p[0] - x, p[1] - y), abs((p[2] - yaw + math.pi) % (2 * math.pi) - math.pi)

    for attempt in range(retries + 1):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        t_send = time.time()
        while time.time() - t_send < wait:
            rclpy.spin_once(node, timeout_sec=0.05)
        ok_since, end = None, time.time() + 8.0
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            e = err()
            if e is not None and e[0] <= pos_tol and e[1] <= yaw_tol:
                ok_since = ok_since or time.time()
                if time.time() - ok_since >= hold:
                    print('INIT_OK attempt=%d err=%.3f m %.3f rad' % (attempt + 1, e[0], e[1]))
                    return 0
            else:
                ok_since = None
        print('INIT_RETRY attempt=%d last_err=%s' % (attempt + 1, err()))
    print('INIT_FAIL')
    return 1


if __name__ == '__main__':
    sys.exit(main())
