import sys, time, math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

def yaw_of(q):
    return math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))

class SpeedCmp(Node):
    def __init__(self, path):
        super().__init__('speedcmp')
        self.f = open(path, 'w')
        self.f.write('t,src,v,yaw,x,y,wz\n')
        self.create_subscription(Odometry, '/car_state/odom_GT', lambda m: self.w('gt', m), 10)
        self.create_subscription(Odometry, '/estimated_speed/odom', lambda m: self.w('est', m), 10)
        self.create_subscription(Odometry, '/early_fusion/odom', lambda m: self.w('ekf', m), 10)
        self.create_subscription(AckermannDriveStamped, '/drive', self.cmd, 10)
    def w(self, src, m):
        p = m.pose.pose
        self.f.write('%.4f,%s,%.4f,%.5f,%.4f,%.4f,%.4f\n' % (time.time(), src, m.twist.twist.linear.x, yaw_of(p.orientation), p.position.x, p.position.y, m.twist.twist.angular.z))
    def cmd(self, m):
        self.f.write('%.4f,cmd,%.4f,0,0,0,0\n' % (time.time(), m.drive.speed))

def main():
    rclpy.init()
    n = SpeedCmp(sys.argv[1])
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    n.f.close()

main()
