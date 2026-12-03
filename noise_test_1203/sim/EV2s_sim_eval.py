"""EV2: DC1_sim_eval 사본 + pf v2 플래그(--pf-v2), 출발 재시도 절차(1 s 대기·연속 2 s, 0.1 m/0.05 rad, 재시도 최대 4), 맵 활성 관문. 출발 후에는 /initialpose 를 보내지 않는다. 확인용 GT는 실험 장치에만 있다."""
import argparse
import glob
import json
import os
from pathlib import Path
import signal
import subprocess
import time

def extra_yaml(a, out):
    if not a.mppi_params:
        return '/tmp/mppi_extra_empty.yaml'
    kv = [x.split('=') for x in a.mppi_params.split(',')]
    def _fmt(v):
        try:
            return float(v) if (chr(46) in v or chr(101) in v) else int(v)
        except ValueError:
            return chr(34) + v + chr(34)
    body = chr(10).join("    %s: %s" % (k, _fmt(v)) for k, v in kv)
    path = out / 'extra_params.yaml'
    path.write_text('mppi_racer:\n  ros__parameters:\n' + body + '\n')
    return str(path)


p = argparse.ArgumentParser()
p.add_argument('--out', required=True)
p.add_argument('--scene', default='', help='고정 장애물 JSON {id:[x,y,theta]}: 경주 관리자 장애물을 끄고 대신 발행(진단 시험 전용)')
p.add_argument('--obstacles', type=int, default=0)
p.add_argument('--seconds', type=int, default=180)
p.add_argument('--blas-threads', type=int)
p.add_argument('--stamps', action='store_true', help='DC1 시각 계측 기록기 실행(진단 전용)')
p.add_argument('--pkg', default='/tmp/pkg_1dc9dab_run', help='MPPI 코드 경로(PYTHONPATH 앞에 둔다)')
p.add_argument('--k-accel', type=float, default=4.755)
p.add_argument('--k-brake', type=float, default=19.02)
p.add_argument('--mppi-params', default='', help='w_d=30,w_heading=4 형식, MPPI 파라미터를 실행 시 덮어씀')
p.add_argument('--perc-params', default='', help='detect:max_viewing_distance=9.0,tracking:min_nb_meas=5 형식, 인식 노드 파라미터를 실행 시 ros2 param set으로 덮어씀(파일 무수정)')
p.add_argument('--alat', type=float, default=6.0)
p.add_argument('--scale', type=float, default=.70)
p.add_argument('--record', action='store_true')
p.add_argument('--controller', choices=('MPPI','PP','MAP'), default='MPPI')
p.add_argument('--exploration', type=float, default=0.0)
p.add_argument('--laps', type=int, default=10)
p.add_argument('--pose-source', choices=('pf','gt'), default='pf')
p.add_argument('--seed', type=int, default=2026)
p.add_argument('--init-pose', type=float, nargs=3, default=(0.465, 0.303, -0.194), metavar=('X','Y','YAW'),
               help='pf 초기 pose (RViz 2D Pose Estimate와 동일, /initialpose). berlin 레이스라인 출발 위치')
p.add_argument('--no-init-pose', action='store_true', help='초기화를 건너뜀(기존 동작)')
p.add_argument('--init-tol', type=float, default=0.1)
p.add_argument('--pose-lead', type=float, default=0.0, help='frenet_odom_republisher pose_lead_s 를 실행 시점에 설정 (기본 0=끄기)')
p.add_argument('--reverse-recovery', action='store_true', help='실행 시점에 /controller stopped_reverse_recovery_enable=true 로 설정 (기본값·launch는 변경하지 않음)')
p.add_argument('--pf-v2', action='store_true', help='EV2: /tmp/pf_v2 의 pf 변경본을 쓰고 --pf-flags 를 켠다(없으면 원본 pf)')
p.add_argument('--pf-flags', default='pf_fresh_scan=true,pf_log_weights=true,pf_cov_fix=true,pf_init_laser_offset=true',
               help='--pf-v2 일 때 실행 시 ros2 param set 으로 켤 pf 플래그')
p.add_argument('--init-retries', type=int, default=4, help='EV2: 첫 전송 뒤 재전송 최대 횟수')
p.add_argument('--init-wait', type=float, default=1.0, help='EV2: 전송 뒤 확인 시작까지 대기(s)')
p.add_argument('--init-hold', type=float, default=2.0, help='EV2: 기준 이하가 연속 유지돼야 하는 시간(s)')
p.add_argument('--init-pos-tol', type=float, default=0.1)
p.add_argument('--init-yaw-tol', type=float, default=0.05)
a = p.parse_args()
out = Path(a.out)
out.mkdir(parents=True, exist_ok=False)
groups, files, aux = [], [], []
env = os.environ.copy()
env['ROS_DOMAIN_ID'] = '37'
env['PYTHONPATH'] = a.pkg + ':/tmp/codex_speed_scaler:' + env.get('PYTHONPATH','')
if a.pf_v2:
    env['PYTHONPATH'] = '/tmp/pf_v2:' + env['PYTHONPATH']
def command(argv, seconds=8):
    return subprocess.run(argv, env=env, capture_output=True, text=True, timeout=seconds)
def launch(name, argv):
    f = open(out/name, 'w'); files.append(f)
    proc = subprocess.Popen(argv, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    groups.append(proc)
    return proc
INIT_PF = r"""
import math, sys, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
x, y, yaw, pos_tol, yaw_tol, retries, wait, hold, logpath = sys.argv[1:10]
x, y, yaw, pos_tol, yaw_tol, wait, hold = map(float, (x, y, yaw, pos_tol, yaw_tol, wait, hold)); retries = int(retries)
import json
def yaw_of(q): return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
rclpy.init(); n = Node('init_pf', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
last = {}
for k, t in (('gt', '/car_state/pose_GT'), ('pf', '/pf/viz/inferred_pose')):
    n.create_subscription(PoseStamped, t, lambda m, k=k: last.__setitem__(k, (m.pose.position.x, m.pose.position.y, yaw_of(m.pose.orientation), time.time())), 10)
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
msg = PoseWithCovarianceStamped(); msg.header.frame_id = 'map'
msg.pose.pose.position.x = x; msg.pose.pose.position.y = y
msg.pose.pose.orientation.z = math.sin(yaw / 2); msg.pose.pose.orientation.w = math.cos(yaw / 2)
end = time.time() + 6
while time.time() < end and pub.get_subscription_count() < 2: rclpy.spin_once(n, timeout_sec=0.1)
def errs():
    # pf/GT 표본이 둘 다 0.15 s 이내에 갱신됐을 때만 유효(오래됐거나 pf 갱신이 멈추면 None)
    if 'gt' not in last or 'pf' not in last: return None
    now = time.time()
    if now - last['gt'][3] > 0.15 or now - last['pf'][3] > 0.15: return None
    g, p = last['gt'], last['pf']
    return math.hypot(g[0] - p[0], g[1] - p[1]), abs((g[2] - p[2] + math.pi) % (2 * math.pi) - math.pi)
log = dict(pos_tol=pos_tol, yaw_tol=yaw_tol, wait_s=wait, hold_s=hold, max_retries=retries, attempts=[])
ok = False
for attempt in range(retries + 1):
    t_send = time.time(); pub.publish(msg)
    rec = dict(attempt=attempt, sent_wall=t_send, check_err_pos=None, check_err_yaw=None, success=False)
    while time.time() - t_send < wait: rclpy.spin_once(n, timeout_sec=0.05)
    e = errs()
    if e: rec['check_err_pos'], rec['check_err_yaw'] = e
    ok_since = None; end = time.time() + 8.0
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
        e = errs()
        if e is not None and e[0] <= pos_tol and e[1] <= yaw_tol:
            ok_since = ok_since or time.time()
            if time.time() - ok_since >= hold:
                rec['success'] = True; rec['final_err_pos'], rec['final_err_yaw'] = e; break
        else:
            ok_since = None
            if e is not None: rec['last_err_pos'], rec['last_err_yaw'] = e
    log['attempts'].append(rec)
    if rec['success']: ok = True; break
log['success'] = ok; log['first_try_success'] = bool(ok and len(log['attempts']) == 1); log['retries_used'] = len(log['attempts']) - 1
open(logpath, 'w').write(json.dumps(log, indent=1))
print('INIT_OK' if ok else 'INIT_FAIL', 'attempts=%d' % len(log['attempts'])); sys.exit(0 if ok else 1)
"""
reason = 'setup_failed'; init_failed = False
try:
    launch('base.log', ['ros2','launch','stack_master','base_system_launch.xml',
                       'map_name:=berlin',f'pose_source:={a.pose_source}'])
    ready = False
    for _ in range(40):
        time.sleep(2)
        try:
            r = command(['ros2','param','set','/speed_scaler','global_limit','0.0'],4)
            if r.returncode == 0 and 'successful' in r.stdout.lower():
                ready = True; break
        except subprocess.TimeoutExpired:
            pass
    if not ready:
        raise RuntimeError('speed_scaler not ready')
    time.sleep(12)
    f_ = open(out/'posecmp.log', 'w'); files.append(f_)
    aux.append(subprocess.Popen(['python3', '/home/misys/EV1_posecmp.py', str(out/'posecmp.csv')], env=env, stdout=f_, stderr=subprocess.STDOUT, start_new_session=True))
    f3_ = open(out/'speedcmp.log', 'w'); files.append(f3_)
    aux.append(subprocess.Popen(['python3', '/home/misys/speedcmp.py', str(out/'speedcmp.csv')], env=env, stdout=f3_, stderr=subprocess.STDOUT, start_new_session=True))
    if a.stamps:
        f2_ = open(out/'stamps.log', 'w'); files.append(f2_)
        aux.append(subprocess.Popen(['python3', '/home/misys/DC1_stamps.py', str(out/'stamps.csv')], env=env, stdout=f2_, stderr=subprocess.STDOUT, start_new_session=True))
    if a.pose_lead != 0.0:
        r = command(['ros2','param','set','/frenet_odom_republisher','pose_lead_s',str(a.pose_lead)],10)
        (out/'pose_lead.txt').write_text(r.stdout+r.stderr)
        if r.returncode != 0 or 'successful' not in r.stdout.lower():
            raise RuntimeError('pose_lead set failed')
    # 맵 활성 관문: map_server active + pf 가 맵을 읽었는지
    ok_map = False
    for _ in range(20):
        lc = command(['ros2','lifecycle','get','/map_server'],6)
        if 'active' in lc.stdout and 'Done loading map' in (out/'base.log').read_text(errors='replace'):
            ok_map = True; break
        time.sleep(2)
    (out/'map_gate.txt').write_text('OK' if ok_map else 'FAILED')
    if not ok_map:
        raise RuntimeError('map not ready')
    if a.pf_v2:
        lines = []
        kv = [x.split('=') for x in a.pf_flags.split(',') if x] + [('pf_diag_csv', str(out/'pf_diag.csv'))]
        for k, v in kv:
            for _t in range(10):
                rr = command(['ros2','param','set','/particle_filter',k,v],15)
                if rr.returncode == 0 and 'successful' in rr.stdout.lower():
                    lines.append(f'{k}={v}: OK'); break
                time.sleep(1)
            else:
                lines.append(f'{k}={v}: FAILED'); raise RuntimeError('pf flag set failed: '+k)
        (out/'pf_flags_applied.txt').write_text(chr(10).join(lines)+chr(10))
    if not a.no_init_pose:
        r = command(['python3','-c',INIT_PF,*map(str,a.init_pose),str(a.init_pos_tol),str(a.init_yaw_tol),str(a.init_retries),
                     str(a.init_wait),str(a.init_hold),str(out/'init_log.json')],12 + 12 * (a.init_retries + 1))
        (out/'init_pose.txt').write_text(r.stdout+r.stderr)
        if r.returncode != 0 or 'INIT_OK' not in r.stdout:
            init_failed = True
            raise RuntimeError('pf init failed')
    launch('race.log',['ros2','launch','race_manager','race_manager_launch.xml',
                      'map_name:=berlin',f'seed:={a.seed}',f'num_obstacles:={a.obstacles}',
                      'plot:=false',f'log_dir:={out}'])
    time.sleep(4)
    if a.scene:
        command(['pkill','-f','lib/race_manager/obstacle_spawner'],10)
        (out/'scene.json').write_text(a.scene)
        launch('scene.log',['python3','/home/misys/scene_pub.py',a.scene])
        time.sleep(2)
    if a.record:
        launch('bag.log',['ros2','bag','record','-o',str(out/'bag'),'/scan',
            '/perception/detection/raw_obstacles','/perception/obstacles',
            '/car_state/pose','/global_waypoints','/sim/obstacles'])
    for _try in range(4):
        r = command(['ros2','param','set','/speed_scaler','global_limit',str(a.scale)],20)
        (out/'scale.txt').write_text(r.stdout+r.stderr)
        if r.returncode == 0 and 'successful' in r.stdout.lower():
            break
        time.sleep(3)
    if r.returncode != 0 or 'successful' not in r.stdout.lower():
        raise RuntimeError('scale set failed')
    if a.controller == 'MPPI':
        launch('mppi.log',['ros2','launch','/tmp/codex_cpp_launch.xml','seed:=2026',
                           f'blas_threads:={a.blas_threads or 1}',
                           f'a_lat_max:={a.alat}', f'k_accel:={a.k_accel}', f'k_brake:={a.k_brake}', f'extra_params:={extra_yaml(a, out)}',
                           f'exploration_fraction:={a.exploration}',
                           f'profile_path:={out}/profile.csv', f'log_path:={out}/trace.csv'])
    else:
        launch('controller.log',['ros2','launch','stack_master','head_to_head_launch.xml',
                                 f'ctrl_algo:={a.controller}'])
        if a.reverse_recovery:
            ok = False
            for _ in range(10):
                time.sleep(2)
                try:
                    r = command(['ros2','param','set','/controller','stopped_reverse_recovery_enable','true'],6)
                except subprocess.TimeoutExpired:
                    continue
                if r.returncode == 0 and 'successful' in r.stdout.lower():
                    ok = True; break
            (out/'reverse_recovery.txt').write_text(('OK ' if ok else 'FAILED ')+r.stdout+r.stderr)
            if not ok:
                raise RuntimeError('reverse recovery param set failed')
    if a.perc_params:
        lines = []
        for item in a.perc_params.split(','):
            node_param, val = item.split('=')
            node, prm = node_param.split(':')
            for _t in range(30):
                try:
                    rr = command(['ros2','param','set','/'+node,prm,val],10)
                except subprocess.TimeoutExpired:
                    time.sleep(1); continue
                ok = rr.returncode == 0 and 'successful' in rr.stdout.lower()
                if ok:
                    lines.append(f'{node}.{prm}={val}: OK try {_t+1} {rr.stdout.strip()[:60]}'); break
                time.sleep(1)
            else:
                lines.append(f'{node}.{prm}={val}: FAILED {rr.stdout.strip()[:60]} {rr.stderr.strip()[:60]}')
        (out/'perc_params_applied.txt').write_text(chr(10).join(lines)+chr(10))
    reason = 'time_limit'
    start = time.monotonic()
    while time.monotonic()-start < a.seconds:
        time.sleep(2)
        log = (out/'race.log').read_text(errors='replace')
        if 'wall collision #' in log or 'obstacle collision #' in log:
            reason = 'collision'; break
        if log.count('scorer]: lap ') >= a.laps:
            reason = 'laps_done'; break
        if any(g.poll() is not None for g in groups):
            reason = 'launch_exited'; break
except Exception as error:
    reason = 'init_failed' if init_failed else 'setup_error'
    (out/'exception.txt').write_text(repr(error))
finally:
    (out/'run.json').write_text(json.dumps(dict(reason=reason, domain=37,scale=a.scale,
           map='berlin',harness='EV2',pf_v2=a.pf_v2,pf_flags=(a.pf_flags if a.pf_v2 else ''),init_failed=init_failed,pkg=a.pkg,seed=a.seed,laps=a.laps,pose_source=a.pose_source,obstacles=a.obstacles,blas_threads=a.blas_threads,
           a_lat_max=a.alat,
           recording=a.record,
           controller=a.controller,reverse_recovery=a.reverse_recovery,
           exploration_fraction=a.exploration,
           seconds=(time.monotonic()-start) if 'start' in globals() else None),indent=2))
    # Stop the controller, then scorer and base; signal only this run's groups.
    for proc in reversed(groups + aux):
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try: proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                try: proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
    for f in files: f.close()
for path in glob.glob(str(out/'race_result_*.json')):
    r = command(['ros2','run','race_manager','report','--no-show',path],20)
    (out/'report.log').write_text(r.stdout+r.stderr)
print(reason, out)
