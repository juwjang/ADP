"""Command-based longitudinal velocity model; not a speed sensor."""
import math
from collections import deque

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped


class SpeedEstimator(Node):
    def __init__(self):
        super().__init__('speed_estimator')
        defaults = {
            'drive_topic': '/drive', 'output_topic': '/estimated_speed/odom',
            'rate_hz': 50.0, 'time_constant': 0.12, 'max_accel': 8.0,
            'max_decel': 10.0, 'speed_gain': 0.97,
            'max_speed': 12.0, 'command_timeout': 0.5,
            'velocity_variance': 0.01, 'lateral_variance': 0.1,
            'pf_topic': '/pf/viz/inferred_pose', 'pf_window_s': 0.20,
            'pf_stale_s': 0.3, 'pf_gain': 3.0, 'pf_max_step': 0.5,
            'pf_max_velocity': 20.0, 'pf_max_jump': 0.8,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        for key in ('rate_hz', 'time_constant', 'max_accel', 'max_decel', 'speed_gain', 'max_speed',
                    'command_timeout', 'velocity_variance', 'lateral_variance'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0.0:
                raise ValueError(key + ' must be finite and positive')
        for key in ('pf_window_s', 'pf_stale_s', 'pf_max_velocity', 'pf_max_jump'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0.0:
                raise ValueError(key + ' must be finite and positive')
        for key in ('pf_gain', 'pf_max_step'):
            if not math.isfinite(self.p[key]) or self.p[key] < 0.0:
                raise ValueError(key + ' must be finite and nonnegative')
        self.pf_samples = deque()
        self.pf_last_received = None
        self.debug_since = self.get_clock().now()
        self.debug_ticks = 0
        self.debug_applied = 0
        self.debug_abs_error = 0.0
        self.target = 0.0
        self.speed = 0.0
        self.last_command = None
        self.last_tick = self.get_clock().now()
        self.create_subscription(AckermannDriveStamped, self.p['drive_topic'], self.drive_cb, 10)
        self.create_subscription(PoseStamped, self.p['pf_topic'], self.pf_cb, 10)
        self.get_logger().info('Speed estimator parameters: ' + ', '.join(
            '{}={}'.format(key, self.p[key]) for key in defaults))
        self.pub = self.create_publisher(Odometry, self.p['output_topic'], 10)
        self.create_timer(1.0 / self.p['rate_hz'], self.tick)

    def pf_cb(self, msg):
        now = self.get_clock().now()
        pos = msg.pose.position
        q = msg.pose.orientation
        values = (pos.x, pos.y, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(value) for value in values):
            self.pf_samples.clear()
            self.pf_last_received = None
            return
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(norm) or norm < 1e-12:
            self.pf_samples.clear()
            self.pf_last_received = None
            return
        x, y, z, w = q.x/norm, q.y/norm, q.z/norm, q.w/norm
        yaw = math.atan2(2.0 * (w*z + x*y), 1.0 - 2.0 * (y*y + z*z))
        if self.pf_samples:
            previous = self.pf_samples[-1]
            elapsed = (now - previous[0]).nanoseconds * 1e-9
            distance = math.hypot(pos.x - previous[1], pos.y - previous[2])
            if (elapsed <= 0.0 or elapsed > self.p['pf_stale_s'] or
                    distance > self.p['pf_max_jump'] or
                    distance / elapsed > self.p['pf_max_velocity']):
                self.pf_samples.clear()
        self.pf_samples.append((now, pos.x, pos.y, yaw))
        self.pf_last_received = now
        while len(self.pf_samples) > 1 and (now - self.pf_samples[0][0]).nanoseconds * 1e-9 > self.p['pf_window_s']:
            self.pf_samples.popleft()

    def pf_speed(self, now):
        if self.pf_last_received is None:
            return None
        age = (now - self.pf_last_received).nanoseconds * 1e-9
        if age < 0.0 or age > self.p['pf_stale_s']:
            self.pf_samples.clear()
            self.pf_last_received = None
            return None
        if len(self.pf_samples) < 2:
            return None
        first, last = self.pf_samples[0], self.pf_samples[-1]
        span = (last[0] - first[0]).nanoseconds * 1e-9
        # Wait for a meaningful fraction of the window to reduce jitter.
        if span < 0.5 * self.p['pf_window_s']:
            return None
        dx, dy = last[1] - first[1], last[2] - first[2]
        return (dx * math.cos(last[3]) + dy * math.sin(last[3])) / span

    def report_correction(self, now):
        elapsed = (now - self.debug_since).nanoseconds * 1e-9
        if elapsed < 0.0:
            self.debug_since = now
            self.debug_ticks = self.debug_applied = 0
            self.debug_abs_error = 0.0
        elif elapsed >= 5.0:
            mean = self.debug_abs_error / self.debug_applied if self.debug_applied else 0.0
            ratio = self.debug_applied / self.debug_ticks if self.debug_ticks else 0.0
            self.get_logger().debug('PF correction: mean_abs_error={:.3f} m/s, applied_ratio={:.1%} ({}/{})'.format(
                mean, ratio, self.debug_applied, self.debug_ticks))
            self.debug_since = now
            self.debug_ticks = self.debug_applied = 0
            self.debug_abs_error = 0.0

    def drive_cb(self, msg):
        value = float(msg.drive.speed)
        if math.isfinite(value):
            self.target = max(-self.p['max_speed'], min(self.p['max_speed'], value)) * self.p['speed_gain']
            self.last_command = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        dt = (now - self.last_tick).nanoseconds * 1e-9
        self.last_tick = now
        if dt <= 0.0:
            return
        if dt > 0.5:
            # Clock reset / long pause: do not extrapolate across the gap.
            self.speed = 0.0
            self.last_command = None
            self.pf_samples.clear()
            self.pf_last_received = None
            return
        valid = self.last_command is not None and 0.0 <= (now - self.last_command).nanoseconds * 1e-9 <= self.p['command_timeout']
        target = self.target if valid else 0.0
        delta = (target - self.speed) * (1.0 - math.exp(-dt / self.p['time_constant']))
        limit = (self.p['max_accel'] if delta > 0.0 else self.p['max_decel']) * dt
        self.speed += max(-limit, min(limit, delta))
        self.debug_ticks += 1
        if self.p['pf_gain'] > 0.0:
            v_pf = self.pf_speed(now)
            if v_pf is not None:
                error = v_pf - self.speed
                step = self.p['pf_gain'] * error * dt
                step = max(-self.p['pf_max_step'], min(self.p['pf_max_step'], step))
                self.speed += step
                self.debug_applied += 1
                self.debug_abs_error += abs(error)
            self.speed = max(0.0, min(self.p['max_speed'], self.speed))
        self.report_correction(now)
        out = Odometry()
        out.header.stamp = now.to_msg()
        out.header.frame_id = 'odom'
        out.child_frame_id = 'car_state/base_link'
        out.pose.pose.orientation.w = 1.0
        out.twist.twist.linear.x = self.speed
        out.twist.covariance[0] = self.p['velocity_variance']
        out.twist.covariance[7] = self.p['lateral_variance']
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SpeedEstimator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
