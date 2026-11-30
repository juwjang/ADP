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
total=0
for case in range(24):
 config={"pred_gap_min":.44} if case%3==1 else {}
 wall=.17 if case%8==1 else 1.2
 tr=Straight(wall);data=dict(config=config,wall=wall)
 if case>=16:
  theta=np.linspace(0,2*np.pi,101)[:-1]
  x=(10*np.cos(theta)).tolist();y=(10*np.sin(theta)).tolist()
  data["track"]=dict(x=x,y=y,v=[1]*100,left=[wall]*100,right=[wall]*100)
  tr=Track(np.array(x),np.array(y),np.ones(100),np.full(100,wall),np.full(100,wall))
 release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5)
 calls=[];expected=[]
 for i in range(150):
  s=0.;d=0.;now=i*.025;v=0
  obs=[[.75 if case%3==1 else 2,1.05 if case%3==1 else 2.3,-.15,.15,0,0]]
  if case%8==2:obs[0][4]=-.2
  if case%8==3 and i>90:obs=[]
  if case%8==4 and i>90:v=.31
  if case%8==5 and i==90:now-=.025
  if case%8==6 and i>90:now+=.151
  state=[0,0,0,v] if case<16 else [10,0,np.pi/2,v]
  row=dict(now=now,state=state,s=s,d=d,steer=0,shield=not(case%8==7 and i>90),
           accel=8.,ttc=.25 if i!=95 else .079,obs=obs,stop=(i==110),reset=(i==120))
  if row["reset"]:release.reset()
  out=release.consider(now,state,s,d,0,row["shield"],8,row["ttc"],obs,tr,row["stop"])
  release.observe(0 if out is None else out)
  expected.append(clean(dict(output=out,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,
   last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())))
  calls.append(row)
 data["calls"]=calls
 actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(data).encode()))
 for i,(a,b) in enumerate(zip(actual,expected)):compare(a,b,f"case={case}/callback={i}")
 total+=len(calls)
print(f"PASS {total} escape output/state/reason differential callbacks (including real A track)")
# Frozen escape_history: real C++ execution, never replayed output.
fixture=json.load(open(sys.argv[2]))
theta=np.linspace(0,2*np.pi,120,endpoint=False)
spec=dict(x=(10*np.cos(theta)).tolist(),y=(10*np.sin(theta)).tolist(),v=[4]*120,left=[2]*120,right=[2]*120)
inp=fixture["escape_input"];calls=[]
for h in fixture["escape_history"]:
 calls.append(dict(now=h["t"],state=inp["state"],s=0,d=0,steer=inp["steer"],shield=True,
 accel=inp["accel"],ttc=inp["ttc"],obs=inp["obstacles"],observe_before=0,observe=0))
actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config={},track=spec,calls=calls)).encode()))
for i,(a,h) in enumerate(zip(actual,fixture["escape_history"])):
 compare(a["output"],h["result"],f"frozen/{i}/output")
 compare(a["active"],h["active"],f"frozen/{i}/active")
 compare(a["details"],h["details"],f"frozen/{i}/details")
print(f"PASS {len(actual)} frozen escape_history callbacks")
# Exact input thresholds and an actual predicted-wall speed fallback.
edge_count=0
for field,base in (("ttc",.08),("ttc",.5),("accel",1.),("v",.1),("v",.3),("now",.15),("now",2.)):
 for value in (np.nextafter(base,-np.inf),base,np.nextafter(base,np.inf)):
  tr=Straight(1.2);release=ShieldStuckRelease(EscapeConfig(),.155,.29,.25,.33,1.5,.5)
  calls=[];expected=[]
  for i in range(83):
   row=dict(now=i*.025,state=[0,0,0,0],s=0,d=0,steer=0,shield=True,accel=1.,ttc=.25,obs=[[2,2.3,-.15,.15,0,0]])
   if i==81:
    if field=="v":row["state"][3]=float(value)
    elif field=="now" and base==.15:row["now"]=2.+float(value)
    else:row[field]=float(value)
   output=release.consider(row["now"],row["state"],0,0,0,True,row["accel"],row["ttc"],row["obs"],tr)
   release.observe(output or 0)
   expected.append(clean(dict(output=output,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())))
   calls.append(row)
  actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config={},calls=calls)).encode()))
  for i,(a,e) in enumerate(zip(actual,expected)):compare(a,e,f"edge/{field}/{value}/{i}")
  edge_count+=1
tr=Straight(1.2);config=dict(hold_s=.025)
release=ShieldStuckRelease(EscapeConfig(**config),.155,.29,.25,.33,1.5,.5)
calls=[];expected=[]
for i in range(4):
 row=dict(now=i*.025,state=[0,0,.1,0],s=0,d=1.0135,steer=0,shield=True,accel=1.,ttc=.25,obs=[[2,2.3,.86,1.16,0,0]])
 # Confirm the high-speed failure is the wall branch, not the gap branch.
 if i==0:
  ok,details=release._safe(row["state"],0,row["d"],0,row["obs"],tr,.3)
  assert not ok and details["reason"]=="predicted_wall"
 out=release.consider(row["now"],row["state"],0,row["d"],0,True,1,.25,row["obs"],tr)
 release.observe(out or 0)
 expected.append(clean(dict(output=out,hold_start=release.hold_start,hold_pos_s=release.hold_pos_s,last_t=release.last_t,last_speed=release.last_speed,active=release.active,details=release.last_details.copy())))
 calls.append(row)
assert any(e["output"] is not None and e["output"]<.3 for e in expected)
actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(config=config,calls=calls)).encode()))
for i,(a,e) in enumerate(zip(actual,expected)):compare(a,e,f"predicted_wall/{i}")
print(f"PASS {edge_count} threshold sequences and predicted_wall lower-speed retry")
