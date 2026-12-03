"""Observe actual probe values, then test their adjacent representable thresholds.
No Python production source edits. Direct _safe and C++ safe use the same probe.
"""
import json, math, subprocess, sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).parents[2]/"python_reference"))
from mppi_racer.stuck_release import EscapeConfig, ShieldStuckRelease
class Straight:
 length=100.;spacing=.1;n=1000
 def __init__(self,wall):self.d_left=np.full(1000,wall);self.d_right=self.d_left.copy()
 def s_diff(self,a,b):return (a-b+50)%100-50
 def project(self,x,y,hint):
  s=np.asarray(x)%100;return np.round(s/.1).astype(int)%1000,s,np.asarray(y)
def clean(v):
 if isinstance(v,dict):return {k:clean(x) for k,x in v.items()}
 if isinstance(v,(bool,np.bool_)):return bool(v)
 if isinstance(v,(float,np.floating)) and not np.isfinite(v):return "inf" if v>0 else "-inf"
 return v
def compare(a,b):
 if isinstance(b,dict):
  assert a.keys()==b.keys(),(a,b)
  for k in b:compare(a[k],b[k])
 elif isinstance(b,(bool,str)) or b is None:assert a==b,(a,b)
 else:np.testing.assert_allclose(a,b,atol=1e-12,rtol=1e-9)
def probe(config,row,wall=1.2):
 release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5)
 captured={}
 def trace(f,event,arg):
  if f.f_code is ShieldStuckRelease._safe.__code__ and event=='return':captured.update(f.f_locals)
  return trace
 sys.settrace(trace)
 try:ok,details=release._safe(row['state'],row['s'],row['d'],row['steer'],row['obs'],Straight(wall),row.get('speed',release.config.speed))
 finally:sys.settrace(None)
 expected=clean(dict(ok=ok,details=details))
 actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config=config,wall=wall,safe_direct=True,calls=[row])).encode()))[0]
 compare(actual,expected)
 captured["cpp_details"]=actual["details"]
 return expected,captured
row=dict(state=[0.,0.,.3,0.],s=0.,d=0.,steer=.2,obs=[[2.,2.3,-.15,.15,0.,0.]])
records=[]
for name,field,local in [('ahead','ahead_min','nearest_ahead'),('corridor','corridor_min','room_left'),('wall','wall_min','wall_min'),('predicted_gap','pred_gap_min','pred_gap'),('predicted_wall','wall_min','pred_wall')]:
 fixture=dict(row,state=[0.,0.,0.,0.],steer=0.) if name=="wall" else row
 baseline,seen=probe({},fixture);value=float(seen[local])
 for direction,threshold in [('below',np.nextafter(value,-np.inf)),('equal',value),('above',np.nextafter(value,np.inf))]:
  result,observed=probe({field:float(threshold)},fixture)
  measured=float(observed[local])
  # Values are measured in the executing original function, not reconstructed.
  if direction=='equal':
   assert measured==threshold,(name,measured,threshold)
   detail_key={'ahead':'ahead_min','wall':'wall_min','predicted_gap':'predicted_gap_min','predicted_wall':'predicted_wall_min'}.get(name)
   if detail_key:assert observed['cpp_details'][detail_key]==threshold,(name,'cpp exact equality',observed['cpp_details'],threshold)
  assert result['ok']==(direction!='above'),(name,direction,result)
  records.append(dict(surface=name,direction=direction,threshold=float(threshold),measured=measured,ok=result['ok'],reason=result['details']['reason']))
# Relative-s wrap, moving boxes, short/long prediction horizons, all speed candidates.
for s in [0.,99.9]:
 for vs,vd in [(0.,0.),(-.4,.2),(.4,-.2)]:
  for horizon in [np.nextafter(.1,0.),.1,np.nextafter(.1,1.),.3]:
   for speed in [.3,.25,.2,.15,.1]:
    r=dict(row,s=s,state=[s,0.,.3,0.],speed=speed,obs=[[(s+2.)%100,(s+2.3)%100,-.15,.15,vs,vd]])
    result,seen=probe({'predict_s':float(horizon)},r)
    records.append(dict(surface='wrap_motion_horizon_speed',s=s,vs=vs,vd=vd,predict_s=float(horizon),speed=speed,measured_prediction_t=float(seen['t']),ok=result['ok'],details=result['details']))
# Stateful release: measured relative motion, active speed equality, forced stop,
# and a predicted-wall failure that succeeds on a slower retry.
def sequence(config,rows,wall=1.2):
 release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5);expected=[]
 for r in rows:
  if r.get('reset'):release.reset()
  if 'observe_before' in r:release.observe(r['observe_before'])
  out=release.consider(r['now'],r['state'],r['s'],r['d'],r['steer'],r['shield'],r['accel'],r['ttc'],r['obs'],Straight(wall),r.get('stop',False))
  release.observe(out or 0.)
  expected.append(clean(dict(output=out,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())))
 actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config=config,wall=wall,calls=rows)).encode()))
 for a,b in zip(actual,expected):compare(a,b)
 return expected
def call(t,**kw):
 r=dict(row,now=t,shield=True,accel=2.,ttc=.25,state=[0.,0.,0.,0.],steer=0.)
 r.update(kw);return r
motion=Straight(1.2).s_diff(.05,0.)
for threshold in [np.nextafter(motion,0.),motion,np.nextafter(motion,1.)]:
 out=sequence(dict(hold_s=.025,stationary_s_max=float(threshold)),[call(0,observe_before=0.),call(.025,s=.05)])
 assert out[-1]['active']==(motion<=threshold)
 records.append(dict(surface='stationary_s_max',threshold=float(threshold),measured=motion,active=out[-1]['active']))
for v in [np.nextafter(.3,0.),.3,np.nextafter(.3,1.)]:
 out=sequence(dict(hold_s=.025),[call(0,observe_before=0.),call(.025),call(.05,state=[0.,0.,0.,float(v)]),call(.075,stop=True),call(.1),call(.125),call(.15)])
 assert out[2]['active']==(v<.3);assert not out[3]['active'];assert out[-1]['active']
 records.append(dict(surface='active_speed_forced_stop',v=float(v),active=out[2]['active'],recovered=out[-1]['active']))
_,seen=probe({},row)
# Set the wall threshold just above the full-speed endpoint; slower candidates pass.
threshold=np.nextafter(float(seen['pred_wall']),np.inf)
rows=[dict(row,now=t,shield=True,accel=2.,ttc=.25,observe_before=0.) for t in [0.,.025]]
out=sequence(dict(hold_s=.025,wall_min=float(threshold)),rows)
assert out[-1]['active'] and .1<=out[-1]['output']<.3,out
records.append(dict(surface='lower_speed_retry',threshold=float(threshold),output=out[-1]['output'],details=out[-1]['details']))
Path('/tmp/adp-escape-geometry.json').write_text(json.dumps(records,indent=2))
print('PASS observed geometry records',len(records),'(each direct probe compared with original Python)')
