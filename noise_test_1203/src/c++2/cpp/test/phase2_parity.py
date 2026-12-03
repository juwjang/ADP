"""Deterministic differential tests against the untouched Phase 2 reference."""
import importlib.util,json,subprocess,sys
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location("reference",Path(sys.argv[2])/"mppi_racer/group_plan.py")
ref=importlib.util.module_from_spec(spec);spec.loader.exec_module(ref)
rng=np.random.default_rng(20261130)
total=0
for case in range(180):
 class Track:
  length=40.;spacing=.1;n=400
  def s_diff(self,a,b):return (a-b+self.length/2)%self.length-self.length/2
 tr=Track()
 tr.d_left=1.2+.4*np.sin(np.arange(400)*.04+case)
 tr.d_right=1.2+.4*np.cos(np.arange(400)*.03+case)
 tr.kappa=.15*np.sin(np.arange(400)*.02)
 options=dict(half_width=.15,clip=(case//2)%3,switching=(case//3)%2,clearance=(case//6)%2,switch_lock=(case%4)*.5)
 options.update([dict(merge=1),dict(ramp_k=1),dict(pair_w=8.),dict(merge=1,ramp_k=1),dict(merge=1,ramp_k=1,pair_w=8.)][case//36])
 po=options.copy();po["switch"]=po.pop("switching")
 gp=ref.GroupPlanner(tr,**po)
 calls=[];expect=[]
 for step in range(35):
  cs=(38+step*.2)%40
  obs=[]
  for i in range((case//6)%6):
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

# Targeted topology, curvature, corridor, clip, pair gates and callback state cases.
base=np.array([[4.,4.3,-.05,.25,0.,0.],[5.5,5.8,-1.05,-.75,0.,0.],[6.,6.3,-.35,-.05,0.,0.]])
checks=0
for mode in (dict(merge=1),dict(ramp_k=1),dict(pair_w=8.),dict(merge=1,ramp_k=1),dict(merge=1,ramp_k=1,pair_w=8.)):
 for case in range(36):
  tr=Track();tr.d_left=np.full(400,[.6,1.1,1.2][case%3]);tr.d_right=np.full(400,[1.3,2.2,1.2][case%3]);tr.kappa=np.full(400,[0.,.45,-.45,1.2][case//9])
  options=dict(half_width=.155,clip=(case//3)%3,clearance=(case//9)%2,switching=1,switch_lock=3.,**mode)
  if case%12==0:options.update(c_pref=0.)
  if case%12==1:options.update(gap=0.)
  po=options.copy();po['switch']=po.pop('switching');gp=ref.GroupPlanner(tr,**po)
  obs=base.copy()
  if case%6==1:obs=obs[:1]
  if case%6==2:obs=np.array([[4.,4.3,.45,.95,0,0],[5.5,5.8,-.95,-.45,0,0],[7.,7.3,.45,.95,0,0]])
  if case%6==3:obs[:,2],obs[:,3]=-obs[:,3].copy(),-obs[:,2].copy()
  if case%6==4:obs[1,:2]=[4.2,4.5]
  if case%6==5:obs=np.array([[2.,2.3,-.15,.15,0,0]])
  if case%12==1:obs[1:,:2]=[4.2,4.5]
  calls=[];expected=[]
  for step in range(7):
   cs=39. if step<4 else 0.
   ob=obs.copy();ob[:,:2]=(ob[:,:2]+cs)%40
   if step in (2,5):ob=np.empty((0,6))
   if step==4:gp.mem=[]
   cd=[0.,-.5,0.,.5,0.,0.,0.][step]
   plan=gp.plan(cs,cd,2.4,ob)
   expected.append((plan,[m.copy() for m in gp.mem]))
   calls.append(dict(s=cs,d=cd,v=2.4,obs=ob.tolist(),clear=step==4,query=[-1,0,.1,2,4,7,12]))
  data=dict(length=40,spacing=.1,left=tr.d_left.tolist(),right=tr.d_right.tolist(),kappa=tr.kappa.tolist(),options=options,calls=calls)
  actual=json.loads(subprocess.check_output([sys.argv[1]],input=json.dumps(data).encode()))
  assert len(actual)==len(expected)
  for i,(a,(e,mem)) in enumerate(zip(actual,expected)):
   assert len(a['memory'])==len(mem),(mode,case,i,'memory size')
   for am,em in zip(a['memory'],mem):
    assert am['side']==em['side'];np.testing.assert_allclose([am['s'],am['d']],[em['s'],em['d']],rtol=1e-9,atol=1e-12)
   a=a['plan'];assert (a is None)==(e is None),(mode,case,i,'presence')
   if e is not None:
    assert a['sides']==list(e['sides']) and a['n']==e['n']
    for k in ('cost','knots_s','knots_d'):np.testing.assert_allclose(a[k],e[k],rtol=1e-9,atol=1e-12,err_msg=f'{mode}/{case}/{i}/{k}')
    np.testing.assert_allclose(a['dref'],ref.dref_profile(e['knots_s'],e['knots_d'],calls[i]['query']),rtol=1e-9,atol=1e-12)
   checks+=1
print(f'PASS {checks} targeted Phase 2 callbacks; pair test weight=8.0; all five feature modes')

for features in (dict(merge=1),dict(ramp_k=1),dict(pair_w=8.),dict(merge=1,ramp_k=1),dict(merge=1,ramp_k=1,pair_w=8.)):
 subprocess.run([sys.executable,'-B',str(Path(__file__).with_name('group_edges.py')),sys.argv[1],sys.argv[2],json.dumps(features)],check=True)
print('PASS 205 additional Phase 2 exact switch-margin/lock/clear/half-even checks')
