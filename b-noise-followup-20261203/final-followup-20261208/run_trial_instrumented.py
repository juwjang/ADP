"""Run one provided-kit trial, with isolated diagnostics and optional IMU relay."""
import argparse,hashlib,json,os,signal,subprocess,threading,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--out',required=True);p.add_argument('--obstacle-seed',type=int,default=2030);p.add_argument('--mppi-seed',type=int,default=1);p.add_argument('--noise-seed',type=int,default=1001);p.add_argument('--sigma',type=float,default=0.);p.add_argument('--bias',type=float,default=0.);p.add_argument('--laps',type=int,default=10);p.add_argument('--obstacles',type=int,default=3);p.add_argument('--relay',action='store_true');a=p.parse_args()
# Fail rather than terminate unrelated or leftover work in this dedicated container.
for entry in Path('/proc').iterdir():
 if not entry.name.isdigit():continue
 try:
  status=(entry/'status').read_text();argv=[x.decode(errors='replace') for x in (entry/'cmdline').read_bytes().split(b'\0') if x];cmd=' '.join(argv[:2])
 except (OSError,ProcessLookupError):continue
 if 'State:\tZ' not in status and any(Path(arg).name in ('gym_bridge','mppi_racer_cpp','ekf_node') for arg in argv[:2]):
  raise SystemExit('Existing trial process '+entry.name+': '+cmd)
out=Path(a.out);monitor=Path(str(out)+'-monitor')
if out.exists() or monitor.exists():raise SystemExit('refusing to overwrite trial')
monitor.mkdir(parents=True);env=dict(os.environ,ROS_DOMAIN_ID='37',ROS_LOCALHOST_ONLY='1',OPENBLAS_NUM_THREADS='1',REPAIR_PF_DIAG=str(monitor/'pf_timing.csv'),ADP_DIAG_DIR=str(monitor),PYTHONPATH='/tools:'+os.environ.get('PYTHONPATH',''))
# Change only this isolated container's installed EKF test configuration.
from ament_index_python.packages import get_package_share_directory
cfg=Path(get_package_share_directory('state_estimation'))/'config/ekf_gt_free.yaml'
original=Path('/kit/jang_work_20261201/gt_removal_patches/state_estimation/config/ekf_gt_free.yaml').read_text()
configured=original.replace('imu0: /vesc/sensors/imu/raw','imu0: /b_noise/imu') if a.relay else original
if ('imu0: /b_noise/imu' in configured)!=a.relay:raise SystemExit('EKF config replacement failed')
cfg.write_text(configured);(monitor/'ekf.yaml').write_text(configured)
metadata=dict(arguments=vars(a),kit_sha='251497251b65fee4d574e0648843b61eba2877a6',start_wall_ns=time.time_ns(),start_steady_ns=time.monotonic_ns(),ekf_sha256=hashlib.sha256(configured.encode()).hexdigest())
(monitor/'manifest.json').write_text(json.dumps(metadata,indent=2))
processes=[];files=[];stop=threading.Event()
def launch(args,name):
 f=(monitor/name).open('w');files.append(f);proc=subprocess.Popen(args,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);processes.append(proc);return proc
cpu=launch(['python3','/tools/cpu_monitor.py',str(monitor/'cpu.jsonl')],'cpu.log')
rec=launch(['python3','/tools/record_signals.py',str(monitor)],'recorder.log')
ready_deadline=time.monotonic()+15
while not (monitor/'recorder_ready.json').is_file():
 if rec.poll() is not None or time.monotonic()>ready_deadline:raise SystemExit('Recorder readiness failed before harness launch')
 time.sleep(.05)
metadata['recorder_ready']=json.loads((monitor/'recorder_ready.json').read_text())
if a.relay:
 relay=launch(['python3','/tools/noise_relay.py','--ros-args','-p',f'gaussian_std:={a.sigma}','-p',f'constant_bias:={a.bias}','-p',f'noise_seed:={a.noise_seed}','-p','stats_path:='+str(monitor/'relay.json')],'relay.log')
def capture():
 while not stop.wait(5):
  try:r=subprocess.run(['ros2','param','get','/mppi_racer','gap_close'],env=env,text=True,capture_output=True,timeout=6)
  except subprocess.TimeoutExpired:continue
  if r.returncode==0:
   q=subprocess.run(['python3','/tools/snapshot_parameters.py'],env=env,text=True,capture_output=True,timeout=65)
   (monitor/'parameters.json').write_text(q.stdout);(monitor/'parameters.stderr').write_text(q.stderr)
   return
thread=threading.Thread(target=capture,daemon=True);thread.start()
run=launch(['bash','/kit/noise_test_1203/run.sh',str(out),str(a.obstacle_seed),str(a.mppi_seed),str(a.laps),str(a.obstacles)],'harness.log')
try:
 metadata['returncode']=run.wait(timeout=480)
except subprocess.TimeoutExpired:
 metadata['timeout']=True;os.killpg(run.pid,signal.SIGINT)
 try:run.wait(timeout=20)
 except subprocess.TimeoutExpired:os.killpg(run.pid,signal.SIGTERM)
finally:
 stop.set();thread.join(timeout=60)
 for proc in reversed(processes):
  if proc.poll() is None:
   os.killpg(proc.pid,signal.SIGINT)
   try:proc.wait(timeout=15)
   except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM);proc.wait(timeout=5)
 for f in files:f.close()
 metadata['end_wall_ns']=time.time_ns();metadata['end_steady_ns']=time.monotonic_ns()
 (monitor/'manifest.json').write_text(json.dumps(metadata,indent=2))
print(json.dumps(metadata))

raise SystemExit(124 if metadata.get('timeout') else metadata.get('returncode', 1))
