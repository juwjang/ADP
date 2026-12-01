"""Command-based longitudinal velocity model; not a speed sensor."""
import math

import rclpy
from rclpy.node import Node
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry


class SpeedEstimator(Node):
    def __init__(self):
        super().__init__('speed_estimator')
        defaults = {
            'drive_topic': '/drive', 'output_topic': '/estimated_speed/odom',
            'rate_hz': 50.0, 'time_constant': 0.12, 'max_accel': 8.0,
            'max_decel': 10.0, 'speed_gain': 0.97,
            'max_speed': 12.0, 'command_timeout': 0.5,
            'velocity_variance': 0.01, 'lateral_variance': 0.1,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = {key: self.get_parameter(key).value for key in defaults}
        for key in ('rate_hz', 'time_constant', 'max_accel', 'max_decel', 'speed_gain', 'max_speed',
                    'command_timeout', 'velocity_variance', 'lateral_variance'):
            if not math.isfinite(self.p[key]) or self.p[key] <= 0.0:
                raise ValueError(key + ' must be finite and positive')
        self.target = 0.0
        self.speed = 0.0
        self.last_command = None
        self.last_tick = self.get_clock().now()
        self.create_subscription(AckermannDriveStamped, self.p['drive_topic'], self.drive_cb, 10)
        self.pub = self.create_publisher(Odometry, self.p['output_topic'], 10)
        self.create_timer(1.0 / self.p['rate_hz'], self.tick)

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
            return
        valid = self.last_command is not None and 0.0 <= (now - self.last_command).nanoseconds * 1e-9 <= self.p['command_timeout']
        target = self.target if valid else 0.0
        delta = (target - self.speed) * (1.0 - math.exp(-dt / self.p['time_constant']))
        limit = (self.p['max_accel'] if delta > 0.0 else self.p['max_decel']) * dt
        self.speed += max(-limit, min(limit, delta))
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
