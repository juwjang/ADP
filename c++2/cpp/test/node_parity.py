"""Execute original Python node callbacks with deterministic injected MPPIResult."""
import sys,json,subprocess,math,inspect
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import rclpy
sys.path.insert(0,str(Path(__file__).parents[2]/'python_reference'))
from mppi_racer import node as original
from f110_msgs.msg import Wpnt,WpntArray,Obstacle,ObstacleArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
wire="--wire" in sys.argv
long="--long" in sys.argv
metrics=[]
rclpy.init();total=0
markers={'if self.cond_decel and len(self.obstacles):':'base_speed','if self._vis_s is not None:':'cond','if self.unstick_s > 0.0:':'visibility','if self.start_cap_s > 0.0:':'unstick','self.publish(steer_out, speed)':'start_cap','self._last_steer_out = steer_out':'steer_lpf'}
lines={i:markers[line.strip()] for i,line in enumerate(Path(original.__file__).read_text().splitlines(),1) if line.strip() in markers}

try:
 for case in (range(20) if not long else [1,4,18,19]):
  params=dict(samples=8,horizon=5,delay_comp_s=.03 if case%2 else 0.,steer_lpf_alpha=.4,speed_lookahead_steps=case%3,speed_lookahead_vmin=1.,speed_profile_mode=(case//3)%3,start_cap_s=.3,start_speed_cap=1.5,unstick_s=.1,unstick_hold_s=.15,unstick_speed=.8,shield_speed=1.5,raw_obstacles=bool(case%2),cond_decel=bool(case%3),shield_stop_dist=3. if case%4==0 else 0.,shield_stuck_escape=bool(case%2))
  if case>=18:params.update(shield_stuck_escape=True,raw_obstacles=False,unstick_s=0.,shield_stop_dist=0.)
  theta=np.arange(60)*2*np.pi/60;track=dict(x=(10*np.cos(theta)).tolist(),y=(10*np.sin(theta)).tolist(),v=[1.]*60,l=[2.]*60,r=[2.]*60)
  declare=original.MPPIRacer.declare_parameter
  with patch.object(original.MPPIRacer,'declare_parameter',lambda self,key,default:declare(self,key,params.get(key,default))):node=original.MPPIRacer()
  wp=WpntArray()
  for i in list(range(60))+[0]:
   w=Wpnt();w.x_m=track['x'][i];w.y_m=track['y'][i];w.vx_mps=1.;w.d_left=2.;w.d_right=2.;wp.wpnts.append(w)
  node.waypoints_cb(wp);node.mppi.speed_profile=lambda idx:2.;node.mppi._idx=0
  if case%3==0:
   params['vis_s']=[0.,1.,60.];params['vis_v']=[.5,1.,.7];node._vis_s=np.array(params['vis_s']);node._vis_v=np.array(params['vis_v'])
  frames=[];expected=[];now=0.
  if wire:
   # Test adapter only: original control callback and original publish still run.
   publish=node.publish
   def wire_publish(steer,speed):
    publish(steer,speed)
    node._steering.command(float(np.float32(steer)),now)
    if node._stuck_release:node._stuck_release.observe(float(np.float32(speed)))
   node.publish=wire_publish
  for i in range(1200 if long else (130 if case>=18 else 70)):
   now += [.025,.018,.04,.027][i%4]
   angle=-.01 if case%3==0 else 0.
   state=[10.*math.cos(angle),10.*math.sin(angle),math.pi/2+angle,0. if i%7<3 else 1.2]
   values=[.7*math.sin(i),(-1. if i%4==0 else 2.),1.,i%5==0]
   if case>=18:state[3]=0.;values=[0.,2.,0.,i<110]
   traj=[[10.,0.,math.pi/2,0.],[10.,0.,math.pi/2,.4],[10.,0.,math.pi/2,.6]]
   frame=dict(time=now,state=state,result=values,traj=traj,pose=i<32,update=i==12,obstacles=[] if i%9==0 else [[2.,2.3,-.15,.15,0.,0.]],raw=[] if i%11==0 else [[4.,4.3,-.1,.1]]);
   if case>=18:frame.update(pose=True,obstacles=[[2.,2.3,-.15,.15,0.,0.]] if i<115 else [],raw=[])
   if long:
    frame['pose']=not (400<=i%600<430)
    frame['update']=i in (12,600)
    if case<18:state[3]=[0.,.08,1.2,6.][(i//80)%4]
    if case>=18:
     cycle=i%240;values[:]=[.7*math.sin(i/13) if cycle>=115 else 0.,2.,0.,cycle<110]
     state[3]=0. if cycle<115 else 1.2
     frame['obstacles']=[[2.,2.3,-.15,.15,0.,0.]] if cycle<115 else []
   frames.append(frame)
   seen=None;command=None;stages={}
   def step(state,obs,shift,steer_now,profile):
    global seen
    node.mppi._idx=0
    seen=dict(state=state.tolist(),shift=bool(shift),steer_now=steer_now,obstacles=obs.tolist())
    return SimpleNamespace(steer=values[0],accel=values[1],speed=values[2],shield=values[3],min_ttc=.25,traj=np.array(traj))
   class Pub:
    def publish(self,msg):
     global command
     command=[float(msg.drive.steering_angle),float(msg.drive.speed)]
   node.mppi.step=step;node.drive_pub=Pub()
   with patch.object(original.time,'monotonic',return_value=now):
    if frame['update']:
     for w in wp.wpnts:w.vx_mps=2.
     node.waypoints_cb(wp)
    if frame['pose']:
     pose=PoseStamped();pose.pose.position.x=state[0];pose.pose.position.y=state[1];pose.pose.orientation.z=math.sin(state[2]/2);pose.pose.orientation.w=math.cos(state[2]/2);node.pose_cb(pose)
    def boxes(rows):
     msg=ObstacleArray()
     for row in rows:
      box=Obstacle();box.s_start=row[0];box.s_end=row[1];box.d_right=row[2];box.d_left=row[3];box.is_static=True;msg.obstacles.append(box)
     return msg
    node.obstacles_cb(boxes(frame['obstacles']))
    if params['raw_obstacles']:node.raw_cb(boxes(frame['raw']))
    odom=Odometry();odom.twist.twist.linear.x=state[3];node.odom_cb(odom)
    def trace_callback(frame,event,arg):
     if frame.f_code is original.MPPIRacer.control_cb.__code__ and event=='line' and frame.f_lineno in lines:
      key=lines[frame.f_lineno];stages[key]=frame.f_locals['steer_out' if key=='steer_lpf' else 'speed']
     return trace_callback
    sys.settrace(trace_callback)
    try:node.control_cb()
    finally:sys.settrace(None)
    expected.append(dict(stages=stages,command=command,seen=seen,active=bool(node._stuck_release and node._stuck_release.active),target=node._steering.target,observer=node._steering.estimate(now),raw_n=[c["n"] for c in node._raw_conf.cands] if node._raw_conf else []))
  actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(params=params,track=track,frames=frames,wire_feedback=wire)).encode()))
  assert len(actual)==len(expected)
  for i,(a,b) in enumerate(zip(actual,expected)):
   # Wire command is float32; observer retains the documented double policy here.
   np.testing.assert_array_equal(np.asarray(a['command'],dtype=np.float32),np.asarray(b['command'],dtype=np.float32),err_msg=f'{case}/{i}/command')
   np.testing.assert_allclose(a['observer'],b['observer'],atol=1e-12,rtol=1e-9)
   np.testing.assert_allclose(a['target'],b['target'],atol=1e-12,rtol=1e-9)
   assert a['stages'].keys()==b['stages'].keys()
   for key in a['stages']:np.testing.assert_allclose(a['stages'][key],b['stages'][key],atol=1e-12,rtol=1e-9,err_msg=f'{case}/{i}/stage/{key}')
   assert a['active']==b['active'],(case,i,'escape state')
   assert a['raw_n']==b['raw_n'],(case,i,'raw generation')
   assert (a['seen'] is None)==(b['seen'] is None)
   if a['seen'] is not None:
    assert a['seen']['shift']==b['seen']['shift']
    for key in ('state','steer_now','obstacles'):np.testing.assert_allclose(a['seen'][key],b['seen'][key],atol=1e-12,rtol=1e-9,err_msg=f'{case}/{i}/{key}')
  if case>=18:assert any(e['stages'].get('base_speed',0)>0 for e in expected[80:110]),'escape did not activate'
  if long:
   other=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(params=params,track=track,frames=frames,wire_feedback=not wire)).encode()))
   item=dict(case=case,callbacks=len(frames),matched_policy={},policy_difference={},status_counts={k:sum(a['status']==k for a in actual) for k in set(a['status'] for a in actual)})
   for key in ('observer','target','command'):
    ref=[b[key] if key!='command' else [b['stages'].get('steer_lpf',0.),b['stages'].get('start_cap',0.)] for b in expected]
    err=np.abs(np.asarray([a[key] for a in actual])-np.asarray(ref))
    delta=np.abs(np.asarray([a[key] for a in actual])-np.asarray([b[key] for b in other]))
    item['matched_policy'][key]=dict(max_abs=float(err.max()),sum_abs=float(err.sum()))
    item['policy_difference'][key]=dict(max_abs=float(delta.max()),sum_abs=float(delta.sum()))
   item['policy_status_changes']=sum(a['status']!=b['status'] for a,b in zip(actual,other))
   for key in ('state','steer_now'):
    pairs=[(a['seen'][key],b['seen'][key]) for a,b in zip(actual,other) if a['seen'] is not None and b['seen'] is not None]
    delta=np.abs(np.asarray([a for a,b in pairs])-np.asarray([b for a,b in pairs]))
    item['policy_difference'][key]=dict(max_abs=float(delta.max()),sum_abs=float(delta.sum()))
    pairs=[(a['seen'][key],b['seen'][key]) for a,b in zip(actual,expected) if a['seen'] is not None and b['seen'] is not None]
    err=np.abs(np.asarray([a for a,b in pairs])-np.asarray([b for a,b in pairs]))
    item['matched_policy'][key]=dict(max_abs=float(err.max()),sum_abs=float(err.sum()))
   metrics.append(item)
  total+=len(frames);node.destroy_node()
 if long:Path('/tmp/adp-observer-'+('wire' if wire else 'double')+'.json').write_text(json.dumps(metrics,indent=2))
 print('PASS original Python node continuous injected-result callbacks',total)
finally:rclpy.shutdown()
