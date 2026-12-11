import importlib.util,json,subprocess,sys,functools
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location("gp",(Path(sys.argv[2])/"mppi_racer/group_plan.py") if len(sys.argv)>2 else Path(__file__).parents[2]/"python_reference/mppi_racer/group_plan.py")
m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
features=json.loads(sys.argv[3]) if len(sys.argv)>3 else {}
m.GroupPlanner=functools.partial(m.GroupPlanner,**features)
def execute(data):
 data['options'].update(features)
 return subprocess.check_output([sys.argv[1]],input=json.dumps(data).encode())
class Track:
 length=40.;spacing=.1;n=400
 d_left=np.full(400,1.2);d_right=np.full(400,1.2);kappa=np.zeros(400)
 def s_diff(self,a,b):return (a-b+20)%40-20
tr=Track();obs=[[2,2.3,-.15,.15,0,0]]
fixed=m.GroupPlanner(tr,.15);fixed.plan(0,0,1,obs)
a=fixed.plan(0,-.5,1,obs);b=m.GroupPlanner(tr,.15).plan(0,-.5,1,obs)
margin=a["cost"]-b["cost"]
count=0
for lock in (0,2,np.nextafter(2,np.inf)):
 for threshold in (np.nextafter(margin,-np.inf),margin,np.nextafter(margin,np.inf)):
  gp=m.GroupPlanner(tr,.15,switch=1,switch_margin=threshold,switch_lock=lock)
  calls=[];expected=[]
  for d,clear in ((0,False),(-.5,False),(-.5,True),(0,True)):
   if clear:gp.mem=[]
   r=gp.plan(0,d,1,obs)
   expected.append((r,[x.copy() for x in gp.mem]))
   calls.append(dict(s=0,d=d,v=1,obs=obs,clear=clear,query=[-1,0,2,3]))
  data=dict(length=40,spacing=.1,left=tr.d_left.tolist(),right=tr.d_right.tolist(),kappa=tr.kappa.tolist(),
   options=dict(half_width=.15,switching=1,switch_margin=threshold,switch_lock=lock),calls=calls)
  out=json.loads(execute(data))
  for i,(a,(r,mem)) in enumerate(zip(out,expected)):
   assert a["memory"]==mem,(lock,threshold,i,"memory")
   assert a["plan"]["sides"]==list(r["sides"]),(lock,threshold,i,"side")
   for k in ("cost","knots_s","knots_d"):np.testing.assert_allclose(a["plan"][k],r[k],rtol=1e-9,atol=1e-12)
   count+=1
# Distinct walls make half-even sampling observable; spacing=1 avoids decimal half ambiguity.
tr.spacing=1;tr.n=40;tr.d_left=np.array([.6 if i%2 else 1.2 for i in range(40)])
tr.d_right=np.full(40,1.2);tr.kappa=np.zeros(40)
for s in (-.5,.5,1.5,2.5,39.5):
 obs=[[s,s+.4,-.15,.15,0,0]]
 gp=m.GroupPlanner(tr,.15)
 r=gp.plan(s-1,0,1,obs)
 call=dict(s=s-1,d=0,v=1,obs=obs,clear=False,query=[0,1])
 data=dict(length=40,spacing=1,left=tr.d_left.tolist(),right=tr.d_right.tolist(),kappa=tr.kappa.tolist(),options={},calls=[call])
 a=json.loads(execute(data))[0]["plan"]
 assert a["sides"]==list(r["sides"])
 for k in ("cost","knots_s","knots_d"):np.testing.assert_allclose(a[k],r[k],rtol=1e-9,atol=1e-12)
 count+=1
print(f"PASS {count} switch-margin/lock/clear/half-even checks")
