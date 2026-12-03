"""Deterministic differential tests against the untouched Phase 1 reference."""
import importlib.util,json,subprocess,sys
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location("reference",Path(__file__).parents[2]/"python_reference/mppi_racer/group_plan.py")
ref=importlib.util.module_from_spec(spec);spec.loader.exec_module(ref)
rng=np.random.default_rng(20261130)
total=0
for case in range(90):
 class Track:
  length=40.;spacing=.1;n=400
  def s_diff(self,a,b):return (a-b+self.length/2)%self.length-self.length/2
 tr=Track()
 tr.d_left=1.2+.4*np.sin(np.arange(400)*.04+case)
 tr.d_right=1.2+.4*np.cos(np.arange(400)*.03+case)
 tr.kappa=.15*np.sin(np.arange(400)*.02)
 options=dict(half_width=.15,clip=case%3,switching=(case//3)%2,clearance=(case//6)%2,switch_lock=(case%4)*.5)
 po=options.copy();po["switch"]=po.pop("switching")
 gp=ref.GroupPlanner(tr,**po)
 calls=[];expect=[]
 for step in range(35):
  cs=(38+step*.2)%40
  obs=[]
  for i in range(case%6):
   s=(1+i*1.7)%40;d=float(rng.uniform(-.5,.5))
   obs.append([s,s+.4,d-.15,d+.15,0,0])
  if step%11==0:obs=[]
  clear=step%17==0
  if clear:gp.mem=[]
  cd=float(rng.uniform(-.3,.3));v=float(rng.uniform(.5,3))
  query=[-3,0,.1,1,4,12,40]
  r=gp.plan(cs,cd,v,obs)
  if r is None:expect.append(None)
  else:
   e={k:np.asarray(r[k]).tolist() for k in ("knots_s","knots_d","sides","cost","n")}
   e["dref"]=ref.dref_profile(r["knots_s"],r["knots_d"],query).tolist();expect.append(e)
  expect[-1]={"plan":expect[-1],"memory":[m.copy() for m in gp.mem]}
  calls.append(dict(s=cs,d=cd,v=v,obs=obs,clear=clear,query=query))
 data=dict(length=40,spacing=.1,left=tr.d_left.tolist(),right=tr.d_right.tolist(),kappa=tr.kappa.tolist(),options=options,calls=calls)
 actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(data).encode()))
 for step,(a,e) in enumerate(zip(actual,expect)):
  assert len(a["memory"])==len(e["memory"]),(case,step,"memory size")
  for am,em in zip(a["memory"],e["memory"]):
   assert am["side"]==em["side"],(case,step,"memory side")
   np.testing.assert_allclose([am["s"],am["d"]],[em["s"],em["d"]],rtol=1e-9,atol=1e-12)
  a,e=a["plan"],e["plan"]
  assert (a is None)==(e is None),(case,step,"presence")
  if a is None:continue
  for k in e:
   if k in ("sides","n"):assert a[k]==e[k],(case,step,k)
   else:np.testing.assert_allclose(a[k],e[k],rtol=1e-9,atol=1e-12,err_msg=f"{case}/{step}/{k}")
 total+=len(calls)
print(f"PASS: {total} sequential Python/C++ comparisons across {case+1} planner instances")
