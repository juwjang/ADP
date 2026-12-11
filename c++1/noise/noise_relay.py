#!/usr/bin/env python3
"""Development-only Gaussian relay for IMU or Odometry velocity."""
import copy
import math
import random
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry


class NoiseRelay(Node):
    def __init__(self):
        super().__init__('noise_relay')
        for key, value in {
            'mode': 'imu', 'input_topic': '/vesc/sensors/imu/raw',
            'output_topic': '/noise/imu', 'gyro_stddev': 0.0,
            'accel_stddev': 0.0, 'speed_stddev': 0.0, 'seed': 42,
        }.items():
            self.declare_parameter(key, value)
        p = lambda key: self.get_parameter(key).value
        self.mode = p('mode')
        self.gyro = float(p('gyro_stddev'))
        self.accel = float(p('accel_stddev'))
        self.speed = float(p('speed_stddev'))
        if self.mode not in ('imu', 'odom') or p('input_topic') == p('output_topic'):
            raise ValueError('invalid mode or input equals output')
        if any(not math.isfinite(v) or v < 0 for v in (self.gyro, self.accel, self.speed)):
            raise ValueError('noise standard deviations must be finite and nonnegative')
        self.rng = random.Random(int(p('seed')))
        typ = Imu if self.mode == 'imu' else Odometry
        self.pub = self.create_publisher(typ, p('output_topic'), 10)
        self.sub = self.create_subscription(typ, p('input_topic'), self.callback, qos_profile_sensor_data)

    def callback(self, msg):
        out = copy.deepcopy(msg)
        if self.mode == 'imu':
            for field, sigma, cov in (
                (out.angular_velocity, self.gyro, out.angular_velocity_covariance),
                (out.linear_acceleration, self.accel, out.linear_acceleration_covariance),
            ):
                for axis in ('x', 'y', 'z'):
                    setattr(field, axis, getattr(field, axis) + self.rng.gauss(0.0, sigma))
                if cov[0] >= 0.0:
                    for i in (0, 4, 8):
                        cov[i] += sigma * sigma
        else:
            out.twist.twist.linear.x += self.rng.gauss(0.0, self.speed)
            out.twist.covariance[0] += self.speed * self.speed
        self.pub.publish(out)


def main():
    rclpy.init()
    node = NoiseRelay()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
