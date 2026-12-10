"""pf odom_catchup 판정 시험 (시뮬 없음, 컨테이너에서 ROS 환경을 source한 뒤 실행).
usage: python3 pfc1_test.py <지금 pf.py> <후보 pf.py>
 실제 pf 노드를 토픽 입력 없이 만들고(지도·레이 마칭은 실물), lidarCB/odomCB를 직접 부른다.
 T0 끔 동치: 같은 씨앗·같은 입력에서 지금 pf와 후보(odom_catchup=0)의 입자·가중치·추정 자세가 완전히 같다.
 T1 EKF만 끊김(끊긴 동안 스캔 36개, 다음 메시지에 이동이 몰림): 켬은 적용하고 오차가 작다. 끔은 버려서 뒤처진다.
 T2 시뮬도 멈춤(스캔 2개, 차는 제자리인데 EKF만 1.5 m 점프): 켬도 버린다(끔과 완전히 같음).
 T3 창 만료: 끊김 뒤 정상 메시지 3개가 지난 다음의 점프는 버린다.
 T4 말이 안 되는 점프(속도 x 끊긴 시간보다 훨씬 큼): 버린다.
 T5 평소 주행: 켬과 끔이 완전히 같다(난수 소비도 같음)."""
import sys, math, importlib.util, yaml
import numpy as np
import rclpy
import range_libc
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Pose
from PIL import Image

PARAMS = '/home/misys/forza_ws/race_stack/particle_filter/config/localize.yaml'
MAPYAML = '/home/misys/forza_ws/race_stack/stack_master/maps/berlin/berlin.yaml'
X0, Y0, TH0 = 0.465, 0.303, -0.194   # berlin 출발 자세(base_link)
NB = 1080; ANG = np.linspace(-2.35, 2.35, NB)


def load(name, path):
    from importlib.machinery import SourceFileLoader
    spec = importlib.util.spec_from_loader(name, SourceFileLoader(name, path))
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m); return m


def build_map():
    y = yaml.safe_load(open(MAPYAML))
    img = np.array(Image.open(MAPYAML.rsplit('/', 1)[0] + '/' + y['image']).convert('L'), dtype=np.float32) / 255.0
    occ = (1.0 - img) if not y.get('negate', 0) else img
    data = np.full(img.shape, -1, dtype=np.int8)
    data[occ < y.get('free_thresh', 0.25)] = 0; data[occ > y.get('occupied_thresh', 0.65)] = 100
    data = np.flipud(data)
    m = OccupancyGrid()
    m.info.resolution = float(y['resolution']); m.info.width = img.shape[1]; m.info.height = img.shape[0]
    m.info.origin.position.x = float(y['origin'][0]); m.info.origin.position.y = float(y['origin'][1]); m.info.origin.orientation.w = 1.0
    m.data = data.flatten().tolist()
    return m


MAPMSG = None


def make_node(mod, catchup):
    class T(mod.ParticleFiler):
        def get_omap(self):
            self.map_info = MAPMSG.info
            oMap = range_libc.PyOMap(MAPMSG)
            self.MAX_RANGE_PX = int(self.MAX_RANGE_METERS / self.map_info.resolution)
            self.range_method = range_libc.PyRayMarching(oMap, self.MAX_RANGE_PX)
            arr = np.array(MAPMSG.data).reshape((MAPMSG.info.height, MAPMSG.info.width))
            self.permissible_region = np.zeros_like(arr, dtype=bool); self.permissible_region[arr == 0] = 1
            self.map_initialized = True
    pf = T(); pf.ODOM_CATCHUP = catchup
    return pf


def pose_msg(x, y, yaw):
    p = Pose(); p.position.x = x; p.position.y = y; p.orientation.z = math.sin(yaw / 2); p.orientation.w = math.cos(yaw / 2); return p


class Rig:
    """차를 출발 자세에서 진행 방향으로 직선 주행시키며 pf에 스캔과 오도메트리를 넣는다. 오도메트리는 참값을 쓴다."""
    def __init__(self, pf, seed):
        self.pf = pf; self.t = 100.0; self.dist = 0.0; self.odom_dist = 0.0
        np.random.seed(seed); pf.initialize_particles_pose(pose_msg(X0, Y0, TH0))
        pf.last_pose = None; pf.last_odom_stamp = None; pf.odom_initialized = False; pf.odometry_data = np.zeros(3)
        self.trace = []

    def true_pose(self):
        return X0 + self.dist * math.cos(TH0), Y0 + self.dist * math.sin(TH0), TH0

    def scan(self, n=1):
        x, y, th = self.true_pose(); lx, ly = x + 0.27 * math.cos(th), y + 0.27 * math.sin(th)
        q = np.zeros((NB, 3), dtype=np.float32); q[:, 0] = lx; q[:, 1] = ly; q[:, 2] = th + ANG
        out = np.zeros(NB, dtype=np.float32); self.pf.range_method.calc_range_many(q, out)
        m = LaserScan(); m.angle_min = float(ANG[0]); m.angle_max = float(ANG[-1]); m.ranges = np.minimum(out, 30.0).astype(float).tolist()
        for _ in range(n): self.pf.lidarCB(m)

    def odom(self, dt, odom_dist=None, speed=5.0):
        """dt초 뒤의 오도메트리 메시지 하나. odom_dist를 주면 EKF가 알려 주는 누적 거리(참값과 다를 수 있음)."""
        self.t += dt
        if odom_dist is not None: self.odom_dist = odom_dist
        m = Odometry(); m.header.stamp.sec = int(self.t); m.header.stamp.nanosec = int(round((self.t % 1) * 1e9))
        m.pose.pose = pose_msg(X0 + self.odom_dist * math.cos(TH0), Y0 + self.odom_dist * math.sin(TH0), TH0)
        m.twist.twist.linear.x = float(speed)
        self.pf.odomCB(m)
        x, y, _ = self.true_pose(); ip = self.pf.inferred_pose
        err = float('nan') if not isinstance(ip, np.ndarray) else math.hypot(ip[0] - x, ip[1] - y)
        self.trace.append((self.pf.particles.copy(), self.pf.weights.copy(), None if not isinstance(ip, np.ndarray) else ip.copy()))
        return err

    def drive(self, steps, v=5.0):
        err = float('nan')
        for _ in range(steps):
            self.dist += v * 0.02; self.scan(2); err = self.odom(0.02, self.dist, v)
        return err

    def ekf_only_stall(self, v=5.0, gap=0.35):
        """EKF만 끊김: 차는 gap 동안 계속 가고 스캔도 들어온다. 첫 메시지는 이동 0, 다음 메시지에 전부."""
        before = self.odom_dist
        self.dist += v * gap; self.scan(int(gap * 100) + 1)
        self.odom(gap, before, v)                       # 이동 0(오래된 자세)
        self.dist += v * 0.02; self.scan(2)
        return self.odom(0.02, self.dist, v)            # 몰아서 온 이동

    def all_stall(self, v=5.0, gap=0.35):
        """시뮬도 멈춤: 차는 제자리, 스캔도 거의 없음. EKF만 속도 x gap을 적분해 점프한다."""
        before = self.odom_dist
        self.scan(2); self.odom(gap, before, v)
        self.scan(2)
        return self.odom(0.02, before + v * gap, v)     # 틀린 점프(차는 안 움직임)


def same(a, b):
    if len(a.trace) != len(b.trace): return False
    for (p1, w1, i1), (p2, w2, i2) in zip(a.trace, b.trace):
        if not (np.array_equal(p1, p2) and np.array_equal(w1, w2)): return False
        if (i1 is None) != (i2 is None) or (i1 is not None and not np.array_equal(i1, i2)): return False
    return True


def main():
    global MAPMSG
    rclpy.init(args=['--ros-args', '--params-file', PARAMS, '--log-level', 'error'])
    MAPMSG = build_map()
    cur, cand = load('pf_cur', sys.argv[1]), load('pf_cand', sys.argv[2])
    res = {}

    def run(mod, catchup, script, seed=11):
        r = Rig(make_node(mod, catchup), seed); np.random.seed(seed + 1); out = script(r); return r, out

    def s_stall(r):
        r.drive(30); e = r.ekf_only_stall(); e2 = r.drive(10); return e, e2
    def s_all(r):
        r.drive(30); e = r.all_stall(); e2 = r.drive(10); return e, e2
    def s_expire(r):
        r.drive(30); before = r.odom_dist
        r.dist += 5.0 * 0.35; r.scan(36); r.odom(0.35, before, 5.0)        # 끊김, 이동 0
        for _ in range(3): r.scan(2); r.odom(0.02, before, 5.0)            # 정상 간격 메시지 3개(이동 없음)
        r.scan(2); e = r.odom(0.02, r.dist, 5.0)                           # 창이 닫힌 뒤의 점프
        return e, r.drive(5)
    def s_wild(r):
        r.drive(30, v=2.0); before = r.odom_dist
        r.dist += 2.0 * 0.35; r.scan(36); r.odom(0.35, before, 2.0)
        r.scan(2); e = r.odom(0.02, before + 5.0, 2.0)                     # 2 m/s x 0.35 s인데 5 m 점프
        return e, r.drive(5, v=2.0)
    def s_normal(r):
        return r.drive(80), 0.0

    a, _ = run(cur, 0, s_stall); b, _ = run(cand, 0, s_stall)
    a2, _ = run(cur, 0, s_all); b2, _ = run(cand, 0, s_all)
    res['T0 끔 동치(EKF만 끊김·시뮬도 멈춤 입력)'] = same(a, b) and same(a2, b2)

    off, (e_off, e_off2) = run(cand, 0, s_stall); on, (e_on, e_on2) = run(cand, 1, s_stall)
    n_on = getattr(on.pf, 'catchup_applied', 0)
    res['T1 EKF만 끊김: 켬 적용 1번, 직후 오차<0.4 m, 끔은 >1.0 m'] = (n_on == 1 and e_on < 0.4 and e_off > 1.0, 'on %.2f off %.2f applied %d' % (e_on, e_off, n_on))

    off, _ = run(cand, 0, s_all); on, _ = run(cand, 1, s_all)
    res['T2 시뮬도 멈춤: 켬도 버림(끔과 완전히 같음)'] = (getattr(on.pf, 'catchup_applied', 0) == 0 and same(off, on))

    off, _ = run(cand, 0, s_expire); on, _ = run(cand, 1, s_expire)
    res['T3 창 만료 뒤 점프는 버림'] = (getattr(on.pf, 'catchup_applied', 0) == 0 and same(off, on))

    off, _ = run(cand, 0, s_wild); on, _ = run(cand, 1, s_wild)
    res['T4 말이 안 되는 점프는 버림'] = (getattr(on.pf, 'catchup_applied', 0) == 0 and same(off, on))

    off, (e0, _) = run(cand, 0, s_normal); on, (e1, _) = run(cand, 1, s_normal)
    res['T5 평소 주행: 켬과 끔 완전히 같음'] = (same(off, on), 'err %.3f' % e1)

    bad = 0
    for k, v in res.items():
        ok = v[0] if isinstance(v, tuple) else v
        bad += not ok
        print('%s  %s%s' % ('PASS' if ok else 'FAIL', k, '  (%s)' % v[1] if isinstance(v, tuple) and len(v) > 1 else ''))
    print('PFC1_TEST %s (%d failed)' % ('OK' if bad == 0 else 'FAILED', bad))
    rclpy.shutdown()
    sys.exit(1 if bad else 0)


main()
