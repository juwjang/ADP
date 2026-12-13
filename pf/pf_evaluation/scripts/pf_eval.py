#!/usr/bin/env python3
"""PF localization evaluation for the ForzaETH race_stack simulator.

Two measurements, both compare the PF estimate (/car_state/odom) with the
simulator ground truth (/car_state/odom_GT):

  conv : convergence time. The car stands still at the start line, the PF is
         initialised with a deliberate position/heading offset, and we measure
         how long it takes until the error stays below the threshold.
  err  : tracking error while driving. Car and PF are reset to the true start
         pose, the speed limit is raised and the error is logged for a fixed
         duration (or until a collision).

The PF must be started with `-r /initialpose:=/pf/initialpose`, so that the
simulator reset (/initialpose) and the PF initialisation (/pf/initialpose) can
be sent separately.

Usage:
  pf_eval.py conv --label lite --offset 0.5 --yaw 10 --dir 90 --out conv.csv
  pf_eval.py err  --label lite --speed 0.5 --duration 60 --out err.csv
"""
import argparse
import csv
import math
import os
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

# berlin start pose (same as the race_manager start)
START_X, START_Y = 6.009, -11.030
START_QZ, START_QW = -0.7554, 0.6553
START_YAW = 2.0 * math.atan2(START_QZ, START_QW)

CONV_POS = 0.10            # m   : converged when position error below this
CONV_YAW = math.radians(5)  # rad : ... and heading error below this
CONV_HOLD = 1.0            # s   : ... for at least this long


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def set_speed(limit):
    subprocess.run(['ros2', 'param', 'set', '/speed_scaler', 'global_limit', str(limit)],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=15)


class Eval(Node):
    def __init__(self):
        super().__init__('pf_eval')
        self.gt = None
        self.rows = []
        self.t0 = None
        self.pf_count = 0
        self.collision = 'none'
        self.create_subscription(Odometry, '/car_state/odom_GT', self.on_gt, 50)
        self.create_subscription(Odometry, '/car_state/odom', self.on_est, 50)
        self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', self.on_pf, 50)
        self.create_subscription(String, '/sim/collision', self.on_col, 10)
        self.sim_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.pf_pub = self.create_publisher(PoseWithCovarianceStamped, '/pf/initialpose', 10)

    def on_gt(self, m):
        self.gt = m

    def on_pf(self, _):
        if self.t0 is not None:
            self.pf_count += 1

    def on_col(self, m):
        if self.t0 is not None and m.data not in ('none', ''):
            self.collision = m.data

    def on_est(self, m):
        if self.t0 is None or self.gt is None:
            return
        e, g = m.pose.pose, self.gt.pose.pose
        self.rows.append(dict(
            t=time.time() - self.t0,
            err_xy=math.hypot(e.position.x - g.position.x, e.position.y - g.position.y),
            err_yaw_deg=math.degrees(abs(wrap(yaw_of(e.orientation) - yaw_of(g.orientation)))),
            v=self.gt.twist.twist.linear.x,
            gt_x=g.position.x, gt_y=g.position.y,
            est_x=e.position.x, est_y=e.position.y,
        ))

    def pose_msg(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return msg

    def wait_subs(self, timeout=10.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.sim_pub.get_subscription_count() >= 1 and self.pf_pub.get_subscription_count() >= 1:
                return True
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def spin_for(self, sec, stop_on_collision=False):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if stop_on_collision and self.collision != 'none':
                break

    def reset(self, pf_dx=0.0, pf_dy=0.0, pf_dyaw=0.0):
        """Put the car at the start, then initialise the PF (possibly offset)."""
        start = self.pose_msg(START_X, START_Y, START_YAW)
        for _ in range(3):
            self.sim_pub.publish(start)
            self.spin_for(0.2)
        self.spin_for(1.0)
        self.pf_pub.publish(self.pose_msg(START_X + pf_dx, START_Y + pf_dy, START_YAW + pf_dyaw))


def convergence_time(rows):
    ok_since = None
    for r in rows:
        good = r['err_xy'] < CONV_POS and r['err_yaw_deg'] < math.degrees(CONV_YAW)
        if good and ok_since is None:
            ok_since = r['t']
        elif not good:
            ok_since = None
    if ok_since is not None and rows[-1]['t'] - ok_since >= CONV_HOLD:
        return ok_since
    return None


def append_summary(path, row):
    new = not os.path.exists(path)
    with open(path, 'a', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(row.keys()))
        if new:
            w.writeheader()
        w.writerow(row)


def write_trace(path, rows):
    if not rows:
        return
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=['conv', 'err'])
    ap.add_argument('--label', required=True)
    ap.add_argument('--offset', type=float, default=0.0, help='conv: position offset [m]')
    ap.add_argument('--dir', type=float, default=90.0, help='conv: offset direction rel. to heading [deg]')
    ap.add_argument('--yaw', type=float, default=0.0, help='conv: heading offset [deg]')
    ap.add_argument('--window', type=float, default=15.0, help='conv: observation window [s]')
    ap.add_argument('--speed', type=float, default=0.5, help='err: global_limit')
    ap.add_argument('--duration', type=float, default=60.0, help='err: run length [s]')
    ap.add_argument('--out', required=True, help='summary CSV (appended)')
    ap.add_argument('--trace', default='', help='per-sample CSV')
    a = ap.parse_args()

    rclpy.init()
    n = Eval()
    if not n.wait_subs():
        print('WARN: /initialpose or /pf/initialpose has no subscriber')

    if a.mode == 'conv':
        set_speed(0.0)
        ang = START_YAW + math.radians(a.dir)
        n.reset(a.offset * math.cos(ang), a.offset * math.sin(ang), math.radians(a.yaw))
        n.t0 = time.time()
        n.spin_for(a.window)
        ct = convergence_time(n.rows)
        final = n.rows[-20:] if n.rows else []
        row = dict(label=a.label, offset_m=a.offset, dir_deg=a.dir, yaw_deg=a.yaw,
                   conv_time_s='' if ct is None else round(ct, 2),
                   converged=ct is not None,
                   final_err_m=round(sum(r['err_xy'] for r in final) / max(1, len(final)), 3),
                   final_yaw_deg=round(sum(r['err_yaw_deg'] for r in final) / max(1, len(final)), 2))
    else:
        set_speed(0.0)
        n.reset()
        n.spin_for(2.0)               # let the PF settle at the true pose
        n.rows, n.pf_count, n.collision = [], 0, 'none'
        n.t0 = time.time()
        set_speed(a.speed)
        n.spin_for(a.duration, stop_on_collision=True)
        set_speed(0.0)
        r = n.rows
        moving = [x for x in r if x['v'] > 0.3] or r
        errs = sorted(x['err_xy'] for x in moving)
        dur = r[-1]['t'] if r else 0.0
        row = dict(label=a.label, speed_limit=a.speed, duration_s=round(dur, 1),
                   pf_rate_hz=round(n.pf_count / max(dur, 1e-6), 1),
                   v_mean=round(sum(x['v'] for x in moving) / max(1, len(moving)), 2),
                   v_max=round(max((x['v'] for x in r), default=0.0), 2),
                   err_mean_m=round(sum(errs) / max(1, len(errs)), 3),
                   err_p95_m=round(errs[int(0.95 * (len(errs) - 1))], 3) if errs else '',
                   err_max_m=round(errs[-1], 3) if errs else '',
                   yaw_mean_deg=round(sum(x['err_yaw_deg'] for x in moving) / max(1, len(moving)), 2),
                   collision=n.collision)
    append_summary(a.out, row)
    if a.trace:
        write_trace(a.trace, n.rows)
    print(row)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
