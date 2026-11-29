# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
"""EV1: pf-GT 자세 차이 기록기(오프라인 진단 전용). 주행 경로와 분리된 별도 프로세스이며 어떤 토픽도 발행하지 않는다.
usage: python3 EV1_posecmp.py <out.csv>   (ROS 환경 필요, SIGINT/SIGTERM으로 종료하면 마저 기록하고 닫는다)
기록: GT 메시지(/car_state/pose_GT) 도착마다 한 줄. 열: t(GT 헤더 시각, 초), gx,gy,gyaw, px,py,pyaw(/pf/viz/inferred_pose), cx,cy,cyaw(/car_state/pose, 차가 실제로 쓰는 자세), coll(/sim/collision 최근 값)
"""
import sys, math, signal, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Rec(Node):
    def __init__(self, path):
        super().__init__('ev1_posecmp', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.f = open(path, 'w'); self.f.write('t,gx,gy,gyaw,px,py,pyaw,cx,cy,cyaw,coll\n')
        self.p = self.c = None; self.coll = 'none'; self.n = 0
        self.create_subscription(PoseStamped, '/pf/viz/inferred_pose', lambda m: setattr(self, 'p', m), 10)
        self.create_subscription(PoseStamped, '/car_state/pose', lambda m: setattr(self, 'c', m), 10)
        self.create_subscription(String, '/sim/collision', lambda m: setattr(self, 'coll', m.data), 10)
        self.create_subscription(PoseStamped, '/car_state/pose_GT', self.gt, 10)

    def gt(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        g = m.pose; row = [t, g.position.x, g.position.y, yaw_of(g.orientation)]
        for o in (self.p, self.c):
            row += [float('nan')] * 3 if o is None else [o.pose.position.x, o.pose.position.y, yaw_of(o.pose.orientation)]
        self.f.write(','.join('%.4f' % v for v in row) + ',%s\n' % self.coll)
        self.n += 1
        if self.n % 100 == 0: self.f.flush()


def main():
    rclpy.init()
    node = Rec(sys.argv[1])
    signal.signal(signal.SIGTERM, lambda *a: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.f.flush(); node.f.close()
        try: rclpy.shutdown()
        except Exception: pass


main()
