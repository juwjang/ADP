import importlib.util,json,subprocess,sys
from pathlib import Path
import numpy as np
root=Path(__file__).parents[2]/"python_reference/mppi_racer"
def load(name):
 spec=importlib.util.spec_from_file_location(name,root/(name+".py"))
 m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);return m
raw=load("raw_confirm");cond=load("cond_decel")
class Track:
 length=40.;spacing=.1;n=400
 d_left=np.ones(400);d_right=np.ones(400)
 def s_diff(self,a,b):return (a-b+20)%40-20
tr=Track();rng=np.random.default_rng(917)
total=0
def check(a,b,path=""):
 if isinstance(b,dict):
  assert a.keys()==b.keys(),path
  for k in b:check(a[k],b[k],path+"/"+k)
 elif isinstance(b,list):
  assert len(a)==len(b),path
  for i,(x,y) in enumerate(zip(a,b)):check(x,y,path+"/"+str(i))
 elif isinstance(b,(str,bool,int)):assert a==b,(path,a,b)
 else:np.testing.assert_allclose(a,b,atol=1e-12,rtol=1e-9,err_msg=path)
for frames in (1,2,3):
 for case in range(30):
  gp=raw.RawConfirmer(tr,confirm_frames=frames);calls=[];expected=[];t=0
  for step in range(80):
   t+=float(rng.choice([0,.025,.1,np.nextafter(.1,0),np.nextafter(.1,1),.2,1,1.01]))
   dets=[]
   for k in range(case%6):
    s=float(rng.choice([-.3,0,2,39.8])+rng.choice([0,.01,.2]))
    size=float(rng.choice([.15,.8,np.nextafter(.15,0),np.nextafter(.8,1),.3]))
    d=float(rng.choice([-.9,0,.9,np.nextafter(.9,1)]))
    dets.append([s,s+size,d-size/2,d+size/2])
   if step%9==0:dets=[]
   car=None if step%3 else float(rng.choice([0,2,4,39.9]))
   pub=[[2,2.3,-.15,.15,.1,.2]] if step%2 else []
   row=dict(t=t,dets=dets,car=car,pub=pub,s=float(rng.choice([0,1.75,39.9])),d=0.)
   gp.update(t,dets,car)
   conf=gp.confirmed();merged=raw.merge_obstacles(pub,conf,tr)
   cap=cond.cond_decel_cap(tr,row["s"],0,merged,.15,.25)
   candidates=[dict(obs=x["obs"].tolist(),n=x["n"],last=x["last"],first=x["first"],done=x["done"]) for x in gp.cands]
   expected.append(dict(candidates=candidates,confirmed=conf.tolist(),merged=merged.tolist(),cap="inf" if np.isinf(cap) else cap))
   calls.append(row)
  result=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(dict(frames=frames,calls=calls)).encode()))
  check(result,expected,f"frames={frames}/case={case}");total+=len(calls)
print(f"PASS {total} raw state/confirmed/merge/cap differential callbacks")

if len(sys.argv)>2:
 sys.path.insert(0,str(root.parent))
 from mppi_racer.track import Track as RealTrack
 theta=np.linspace(0,2*np.pi,120,endpoint=False)
 track=RealTrack(10*np.cos(theta),10*np.sin(theta),np.full(120,4.),np.full(120,2.),np.full(120,2.))
 frozen=json.load(open(sys.argv[2]))["steps"]
 calls=[dict(t=i*.025,dets=[[3,3.3,-.2,.2]] if i<20 else [],car=i*track.spacing,pub=[],s=0.,d=0.) for i in range(30)]
 data=dict(frames=3,min_size=0,track=dict(length=track.length,spacing=track.spacing,left=track.d_left.tolist(),right=track.d_right.tolist()),calls=calls)
 out=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(data).encode()))
 for i,(a,e) in enumerate(zip(out,frozen)):
  check(a["candidates"],e["raw"],f"frozen/{i}/raw")
  check(a["confirmed"],e["obstacles"],f"frozen/{i}/confirmed")
  check(a["merged"],e["obstacles"],f"frozen/{i}/merged")
 print("PASS 30 frozen continuous raw state callbacks")
