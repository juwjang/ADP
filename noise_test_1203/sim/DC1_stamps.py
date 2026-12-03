"""DC1: 시각 계측 기록기(진단 전용, 발행 없음). pf 입력(스캔·EKF 오도) 시각, pf 발행 시각, 소비 시각을 분리해 재기 위한 원자료를 CSV로 남긴다.
usage: python3 DC1_stamps.py <out.csv>
열: kind,stamp(메시지 헤더 시각, 초),arrival(기록기 도착 시각, 벽시계 초),x,y,yaw,vx
kind: tf_pf(/tf map->laser, stamp=pf가 쓴 EKF 오도 시각), pf_pose(/pf/viz/inferred_pose), cs_pose(/car_state/pose), gt_pose(/car_state/pose_GT), gt_odom(/car_state/odom_GT, vx 포함),
      ekf(/early_fusion/odom), scan(/scan, 포즈 없음)
주의: 시뮬 노드의 스탬프가 벽시계와 같은 기준인지(스탬프-도착 차이가 작은지)는 분석 단계에서 gt_pose로 확인한다."""
import sys, math, time, signal, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def st(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


class Rec(Node):
    def __init__(self, path):
        super().__init__('dc1_stamps')
        self.f = open(path, 'w'); self.f.write('kind,stamp,arrival,x,y,yaw,vx\n'); self.n = 0
        self.create_subscription(TFMessage, '/tf', self.tf, 100)
        for kind, topic in (('pf_pose', '/pf/viz/inferred_pose'), ('cs_pose', '/car_state/pose'), ('gt_pose', '/car_state/pose_GT')):
            self.create_subscription(PoseStamped, topic, lambda m, k=kind: self.pose(k, m), 20)
        for kind, topic in (('gt_odom', '/car_state/odom_GT'), ('ekf', '/early_fusion/odom')):
            self.create_subscription(Odometry, topic, lambda m, k=kind: self.odom(k, m), 20)
        self.create_subscription(LaserScan, '/scan', lambda m: self.row('scan', st(m.header), float('nan'), float('nan'), float('nan'), float('nan')), 20)

    def row(self, kind, stamp, x, y, yaw, vx):
        self.f.write('%s,%.5f,%.5f,%.4f,%.4f,%.4f,%.3f\n' % (kind, stamp, time.time(), x, y, yaw, vx))
        self.n += 1
        if self.n % 200 == 0: self.f.flush()

    def tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'laser':
                self.row('tf_pf', st(t.header), t.transform.translation.x, t.transform.translation.y, 2.0 * math.atan2(t.transform.rotation.z, t.transform.rotation.w), float('nan'))

    def pose(self, k, m):
        p = m.pose; self.row(k, st(m.header), p.position.x, p.position.y, yaw_of(p.orientation), float('nan'))

    def odom(self, k, m):
        p = m.pose.pose; self.row(k, st(m.header), p.position.x, p.position.y, yaw_of(p.orientation), m.twist.twist.linear.x)


def main():
    rclpy.init(); node = Rec(sys.argv[1])
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.f.flush(); node.f.close()
        try: rclpy.shutdown()
        except Exception: pass


main()
