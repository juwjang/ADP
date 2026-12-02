import importlib.util,json,subprocess,sys
from pathlib import Path
import numpy as np
root=Path(__file__).parents[2]/"python_reference"
sys.path.insert(0,str(root))
from mppi_racer.stuck_release import EscapeConfig,ShieldStuckRelease
from mppi_racer.track import Track
class Straight:
 length=100.;spacing=.1;n=1000
 def __init__(self,wall):self.d_left=np.full(1000,wall);self.d_right=self.d_left.copy()
 def s_diff(self,a,b):return (a-b+50)%100-50
 def project(self,x,y,hint):
  s=np.asarray(x)%100;return np.round(s/.1).astype(int)%1000,s,np.asarray(y)
def clean(v):
 if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
 if isinstance(v,(bool,np.bool_)):return bool(v)
 if isinstance(v,(float,np.floating)) and not np.isfinite(v):return "nan" if np.isnan(v) else "inf" if v>0 else "-inf"
 return v
def compare(a,b,path):
 if isinstance(b,dict):
  assert a.keys()==b.keys(),(path,a,b)
  for k in b:compare(a[k],b[k],path+"/"+k)
 elif b is None or isinstance(b,(bool,str)):assert a==b,(path,a,b)
 else:np.testing.assert_allclose(a,b,atol=1e-12,rtol=1e-9,err_msg=path)

count=0
for field,base in [('stationary_s_max',.05),('ahead_min',2.-.29),('corridor_min',1.2-.25-.15-2*.155),('wall_min',1.2-.155),('pred_gap_min',.35),('speed',.3),('speed_min',.1),('predict_s',.1)]:
 for value in (np.nextafter(base,-np.inf),base,np.nextafter(base,np.inf)):
  config=dict(hold_s=.025);config[field]=float(value)
  tr=Straight(1.2);release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5)
  calls=[];expected=[]
  for i in range(8):
   s=.05 if i==2 else 0.
   row=dict(now=i*.025,state=[0,0,0,0],s=s,d=0.,steer=0.,shield=True,accel=2.,ttc=.25,obs=[[2.,2.3,-.15,.15,0.,0.]],stop=i==6)
   output=release.consider(row['now'],row['state'],s,0.,0.,True,2.,.25,row['obs'],tr,row['stop']);release.observe(output or 0.)
   expected.append(clean(dict(output=output,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())));calls.append(row)
  actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config=config,calls=calls)).encode()))
  assert len(actual)==len(expected)
  for i,(a,b) in enumerate(zip(actual,expected)):compare(a,b,f'{field}/{value}/{i}')
  count+=len(calls)
for field in ('accel','ttc'):
 for value in (np.nan,np.inf,-np.inf):
  config=dict(hold_s=.025);tr=Straight(1.2);release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5);calls=[];expected=[]
  for i in range(6):
   accel=value if field=='accel' and i>=3 else 2.;ttc=value if field=='ttc' and i>=3 else .25
   obs=[[2.,2.3,-.15,.15,0.,0.]];output=release.consider(i*.025,[0,0,0,0],0.,0.,0.,True,accel,ttc,obs,tr);release.observe(output or 0.)
   expected.append(clean(dict(output=output,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())))
   calls.append(dict(now=i*.025,state=[0,0,0,0],s=0.,d=0.,steer=0.,shield=True,accel=clean(accel),ttc=clean(ttc),obs=obs))
  actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config=config,calls=calls)).encode()))
  for i,(a,b) in enumerate(zip(actual,expected)):compare(a,b,f'{field}/{value}/{i}')
  count+=len(calls)
print('PASS extra escape parameter neighborhoods/nonfinite transitions',count)
