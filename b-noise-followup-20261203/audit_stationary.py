"""Verify relay->EKF graph without a controller or drive publisher."""
import json,os,signal,subprocess,time,sys
from pathlib import Path
out=Path(sys.argv[1] if len(sys.argv)>1 else '/evidence/stationary-relay');out.mkdir(exist_ok=False)
from ament_index_python.packages import get_package_share_directory
cfg=Path(get_package_share_directory('state_estimation'))/'config/ekf_gt_free.yaml'
s=Path('/kit/jang_work_20261201/gt_removal_patches/state_estimation/config/ekf_gt_free.yaml').read_text();cfg.write_text(s.replace('imu0: /vesc/sensors/imu/raw','imu0: /b_noise/imu'))
env=dict(os.environ,ROS_DOMAIN_ID='37',ROS_LOCALHOST_ONLY='1');procs=[];files=[]
def launch(cmd,name):
 f=(out/name).open('w');files.append(f);p=subprocess.Popen(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);procs.append(p)
try:
 launch(['python3','/tools/noise_relay.py','--ros-args','-p','stats_path:='+str(out/'relay.json')],'relay.log')
 launch(['python3','/tools/record_signals.py',str(out)],'recorder.log')
 launch(['ros2','launch','stack_master','base_system_launch.xml','map_name:=berlin','pose_source:=pf','rviz:=false'],'base.log')
 time.sleep(25)
 for node in ['ekf_filter_node','particle_filter','speed_estimator','frenet_odom_republisher','speed_scaler']:
  r=subprocess.run(['ros2','param','dump','/'+node],env=env,text=True,capture_output=True,timeout=10)
  (out/(node+'-parameters.yaml')).write_text(r.stdout);(out/(node+'-parameters.stderr')).write_text(r.stderr)
 time.sleep(5)
finally:
 for p in reversed(procs):
  if p.poll() is None:
   os.killpg(p.pid,signal.SIGINT)
   try:p.wait(timeout=15)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=5)
 for f in files:f.close()
 cfg.write_text(s)
graph=json.loads((out/'graph.json').read_text());latest=next(g for g in reversed(graph) if any(i['node']=='ekf_filter_node' for i in g['topics']['/b_noise/imu']['subscribers']))
assert not latest['topics']['/drive']['publishers']
assert not any(i['node']=='ekf_filter_node' for i in latest['topics']['/vesc/sensors/imu/raw']['subscribers'])
assert 'imu0: /b_noise/imu' in (out/'ekf_filter_node-parameters.yaml').read_text()
stats=json.loads((out/'relay.json').read_text());assert stats['received']==stats['published'] and stats['received']>200
print('PASS stationary relay -> EKF; no drive publisher',stats)
