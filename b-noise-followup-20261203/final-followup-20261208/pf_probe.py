"""Bounded test-only PF/speed diagnostics. No control publications or algorithm changes."""
import atexit,functools,hashlib,json,math,os,time
from pathlib import Path
import numpy as np
_files=[]
def _stamp(msg):return int(msg.header.stamp.sec)*10**9+int(msg.header.stamp.nanosec)
def _finite(x):return float(x) if x is not None and np.isfinite(x) else None
def _rng():
 state=np.random.get_state()
 return hashlib.sha256(state[1].tobytes()+repr((state[0],state[2:])).encode()).hexdigest()
def _open(obj,role):
 root=Path(os.environ['ADP_DIAG_DIR']);root.mkdir(parents=True,exist_ok=True)
 obj._probe_file=(root/(role+'.jsonl')).open('w',buffering=65536);_files.append(obj._probe_file);obj._probe_count=0;obj._probe_lastflush=time.monotonic()
def _emit(obj,event,**data):
 if obj._probe_count>=60000:return
 obj._probe_count+=1;obj._probe_file.write(json.dumps({'event':event,'mono_ns':time.monotonic_ns(),'wall_ns':time.time_ns(),**data},allow_nan=False,separators=(',',':'))+'\n')
 if time.monotonic()-obj._probe_lastflush>=1:obj._probe_file.flush();obj._probe_lastflush=time.monotonic()
def _weights(w):
 finite=np.isfinite(w);total=float(np.sum(w));sq=float(np.sum(w*w))
 return {'sum':_finite(total),'nonfinite':int(np.count_nonzero(~finite)),'positive':int(np.count_nonzero(w>0)),'ess':_finite(total*total/sq) if sq>0 else None}
def _close():
 for f in _files:
  if not f.closed:f.close()
atexit.register(_close)
def instrument(cls):
 old_init=cls.__init__
 @functools.wraps(old_init)
 def init(self,*args,**kwargs):
  _open(self,'pf_internal');self._probe_scan_seq=0;self._probe_odom_seq=0;self._probe_scan_stamp=None;self._probe_scan_receipt=None;self._probe_resamples=0;self._probe_resets=0
  seed=os.environ.get('ADP_PF_SEED')
  if seed is not None:np.random.seed(int(seed))
  _emit(self,'rng_before_constructor',seed=int(seed) if seed is not None else None,rng_state_sha256=_rng())
  old_init(self,*args,**kwargs)
  _emit(self,'initialized',rng_state_sha256=_rng(),particles=int(self.MAX_PARTICLES))
 cls.__init__=init
 def event(self,name):
  if name=='resample':self._probe_resamples+=1
  if name=='uniform_reset':self._probe_resets+=1
  _emit(self,name,odom_seq=self._probe_odom_seq,scan_seq=self._probe_scan_seq,resamples=self._probe_resamples,resets=self._probe_resets)
 cls._probe_event=event
 old_scan=cls.lidarCB
 def scan(self,msg):
  self._probe_scan_seq+=1;self._probe_scan_stamp=_stamp(msg);self._probe_scan_receipt=time.monotonic_ns()
  _emit(self,'scan_received',seq=self._probe_scan_seq,stamp_ns=self._probe_scan_stamp)
  return old_scan(self,msg)
 cls.lidarCB=scan
 old_odom=cls.odomCB
 def odom(self,msg):
  self._probe_odom_seq+=1;v=msg.twist.twist;p=msg.pose.pose.position;q=msg.pose.pose.orientation
  _emit(self,'odom_received',seq=self._probe_odom_seq,stamp_ns=_stamp(msg),vx=_finite(v.linear.x),vy=_finite(v.linear.y),wz=_finite(v.angular.z),x=_finite(p.x),y=_finite(p.y),yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
  return old_odom(self,msg)
 cls.odomCB=odom
 old_sensor=cls.sensor_model
 def sensor(self,*args,**kwargs):
  result=old_sensor(self,*args,**kwargs);_emit(self,'sensor_weights',odom_seq=self._probe_odom_seq,scan_seq=self._probe_scan_seq,weights=_weights(self.weights));return result
 cls.sensor_model=sensor
 old_mcl=cls.MCL
 def mcl(self,action,observation):
  begin=time.monotonic_ns();_emit(self,'mcl_begin',odom_seq=self._probe_odom_seq,scan_seq=self._probe_scan_seq,scan_stamp_ns=self._probe_scan_stamp,scan_receipt_ns=self._probe_scan_receipt,action=[_finite(v) for v in action],weights=_weights(self.weights))
  result=old_mcl(self,action,observation);_emit(self,'mcl_end',odom_seq=self._probe_odom_seq,duration_ms=(time.monotonic_ns()-begin)/1e6,weights=_weights(self.weights));return result
 cls.MCL=mcl
 old_update=cls.update
 def update(self,*args,**kwargs):
  begin=time.monotonic_ns();result=old_update(self,*args,**kwargs)
  if isinstance(self.inferred_pose,np.ndarray):
   mean=np.mean(self.particles,axis=0);var=np.var(self.particles,axis=0)
   _emit(self,'update_end',odom_seq=self._probe_odom_seq,duration_ms=(time.monotonic_ns()-begin)/1e6,inferred=[_finite(v) for v in self.inferred_pose],particle_mean=[_finite(v) for v in mean],particle_variance=[_finite(v) for v in var],weights=_weights(self.weights))
  return result
 cls.update=update

def instrument_speed(cls):
 old_init=cls.__init__
 def init(self,*a,**kw):
  _open(self,'speed_internal');self._probe_base=0.;self._probe_correction=0.;self._probe_vpf=None;old_init(self,*a,**kw)
 cls.__init__=init
 old_pf=cls.pf_speed
 def pf_speed(self,now):
  value=old_pf(self,now);self._probe_vpf=value;return value
 cls.pf_speed=pf_speed
 old_tick=cls.tick
 def tick(self):
  self._probe_correction=0.;self._probe_vpf=None;self._probe_base=None;before=self.speed;result=old_tick(self)
  _emit(self,'speed_tick',applied=self._probe_base is not None,before=_finite(before),target=_finite(self.target),model_before_pf=_finite(self._probe_base),pf_speed=_finite(self._probe_vpf) if self._probe_vpf is not None else None,pf_correction=_finite(self._probe_correction),after=_finite(self.speed))
  return result
 cls.tick=tick
 old_drive=cls.drive_cb
 def drive(self,msg):
  _emit(self,'drive_consumed',stamp_ns=_stamp(msg),speed=_finite(msg.drive.speed),steer=_finite(msg.drive.steering_angle));return old_drive(self,msg)
 cls.drive_cb=drive