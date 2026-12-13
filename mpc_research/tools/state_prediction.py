"""Timestamp-based constant body-twist prediction, using PF/EKF odometry only."""
import copy
import json
import math
import time


def predict_pose(x, y, yaw, vx, vy, yaw_rate, age):
    """Integrate a constant body-frame twist exactly, including lateral velocity."""
    if not all(math.isfinite(v) for v in (x, y, yaw, vx, vy, yaw_rate, age)) or age < 0:
        raise ValueError('invalid state or negative prediction age')
    angle = yaw_rate * age
    if abs(angle) < 1e-7:
        # Stable sinc expansions retain the straight-motion limit.
        a = age * (1 - angle * angle / 6)
        b = age * (angle / 2 - angle ** 3 / 24)
    else:
        a = math.sin(angle) / yaw_rate
        b = (1 - math.cos(angle)) / yaw_rate
    dx, dy = a * vx - b * vy, b * vx + a * vy
    return (x + math.cos(yaw) * dx - math.sin(yaw) * dy,
            y + math.sin(yaw) * dx + math.cos(yaw) * dy,
            math.atan2(math.sin(yaw + angle), math.cos(yaw + angle)))


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    class StatePrediction(Node):
        def __init__(self):
            super().__init__('lapmin_state_prediction')
            self.declare_parameter('max_age_s', .35)
            self.declare_parameter('gain', 1.)
            self.pub = self.create_publisher(Odometry, '/lapmin/predicted_odom', 10)
            self.diag = self.create_publisher(String, '/lapmin/state_prediction', 100)
            self.create_subscription(Odometry, '/car_state/odom', self.receive, qos_profile_sensor_data)

        def receive(self, message):
            begin = time.perf_counter()
            now = self.get_clock().now()
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            age = now.nanoseconds * 1e-9 - stamp
            accepted = (message.header.frame_id == 'map' and
                        0 <= age <= self.get_parameter('max_age_s').value)
            if accepted:
                p, q, v = message.pose.pose.position, message.pose.pose.orientation, message.twist.twist
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                try:
                    x, y, yaw = predict_pose(p.x, p.y, yaw, v.linear.x, v.linear.y,
                                            v.angular.z, age * self.get_parameter('gain').value)
                except ValueError:
                    accepted = False
                else:
                    out = copy.deepcopy(message)
                    # Preserve the measurement timestamp: downstream logs must
                    # expose its true age rather than concealing input latency.
                    out.pose.pose.position.x, out.pose.pose.position.y = x, y
                    out.pose.pose.orientation.x = out.pose.pose.orientation.y = 0.
                    out.pose.pose.orientation.z = math.sin(yaw / 2)
                    out.pose.pose.orientation.w = math.cos(yaw / 2)
                    self.pub.publish(out)
            self.diag.publish(String(data=json.dumps(dict(age_s=age, accepted=accepted,
                                  compute_ms=(time.perf_counter() - begin) * 1000))))

    rclpy.init()
    node = StatePrediction()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
