"""Reproduce OFF bytes and real A/B versus Phase 2 Python Y traces.
Payloads stay in the requested output directory; first mismatch identifies field/index.
Usage: python phase2_joint.py A_ROOT PHASE1_TRACE PHASE2_TRACE OUTPUT_DIR
"""
import json,sys,subprocess,hashlib
from pathlib import Path
from contextlib import ExitStack
from unittest.mock import patch
import numpy as np
base=Path(sys.argv[1]); old,new=sys.argv[2:4];dest=Path(sys.argv[4]);dest.mkdir(parents=True,exist_ok=True)
sys.path.insert(0,str(base/'mppi/phase2'))
from mppi_racer import mppi,costs
from mppi_racer.track import Track
Y=dict(grp_plan=1,grp_clearance=1,grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.,grp_c_min=.05,squeeze_floor_d=.05,bounds_margin=.08,grp_pair_w=0.,squeeze_slack=.04)
class Writer:
 def __init__(self,path):self.path=path;self.file=path.with_suffix('.bin').open('wb');self.meta=[];self.frame={}
 def put(self,key,value):
  a=np.asarray(value,dtype=np.float64);self.frame[key]=dict(offset=self.file.tell()//8,shape=list(a.shape),size=a.size);a.tofile(self.file)
 def finish(self):self.file.close();self.path.with_suffix('.json').write_text(json.dumps(self.meta))
def reference(data,prefix,mode):
 p=mppi.MPPIParams(**(data['params']|Y|(dict(grp_clip=2,grp_clip_margin=.05) if mode=='yclip' else {})))
 t=data['track'];tr=Track(t['x'],t['y'],t['v'],t['l'],t['r']);ctrl=mppi.MPPI(tr,p,seed=2026);w=Writer(prefix)
 for row in data['frames']:
  w.frame={};stage=ctrl._stage_costs;rollout=ctrl._rollout;dot=np.tensordot;smooth=costs.smoothness_cost;captured={}
  def record_rollout(state,steer,u):
   if len(u)==p.samples:w.put('candidates',u)
   return rollout(state,steer,u)
  def record_stage(traj,*args):
   c,ttc=stage(traj,*args)
   if len(traj)==p.samples:w.put('stage',c);w.put('ttc',ttc);captured['stage']=c.copy()
   return c,ttc
  def record_smooth(*args):
   c=smooth(*args);w.put('totals',captured['stage'].sum(axis=1)+c);return c
  def mean(weights,u,axes):w.put('weights',weights);return dot(weights,u,axes=axes)
  with ExitStack() as stack:
   for obj,key,val in [(ctrl,'_sample_noise',lambda *a,**k:np.asarray(row['noise'])),(ctrl,'_clock',lambda:row['time']),(ctrl,'_rollout',record_rollout),(ctrl,'_stage_costs',record_stage),(costs,'smoothness_cost',record_smooth),(np,'tensordot',mean),(mppi,'rollout_st_fast',None)]:stack.enter_context(patch.object(obj,key,val))
   res=ctrl.step(row['state'],np.asarray(row['obstacles']).reshape(-1,6),shift=row['shift'],steer_now=row['steer_now'])
  w.put('mean_controls',ctrl.u);w.put('trajectory',res.traj);w.put('steer_plan',res.steer_plan)
  for k in ('steer','accel','speed','min_ttc','shield','cost'):w.put(k,getattr(res,k))
  g=ctrl._grp
  if g is not None:
   for k in ('knots_s','knots_d','sides','n','car_s'):w.put(k,g[k])
   w.put('group_cost',g['cost'])
  mem=ctrl._grp_planner.mem if ctrl._grp_planner is not None else []
  w.put('memory',[v for m in mem for v in (m['s'],m['d'],m['side'])]);w.meta.append(w.frame)
 w.finish()
def compare(a,b,exact):
 ma=json.loads(a.with_suffix('.json').read_text());mb=json.loads(b.with_suffix('.json').read_text());assert len(ma)==len(mb)
 aa=np.fromfile(a.with_suffix('.bin'),dtype=np.float64);bb=np.fromfile(b.with_suffix('.bin'),dtype=np.float64)
 maxima={};elements=0
 for i,(fa,fb) in enumerate(zip(ma,mb)):
  assert fa.keys()==fb.keys(),(i,'fields',fa.keys()^fb.keys())
  for key,da in fa.items():
   db=fb[key];assert da['shape']==db['shape'] and da['size']==db['size'],(i,key,'shape')
   av=aa[da['offset']:da['offset']+da['size']];bv=bb[db['offset']:db['offset']+db['size']];elements+=len(av)
   discrete=key in ('sides','n','shield')
   if exact:ok=av.view(np.uint64)==bv.view(np.uint64)
   elif discrete:ok=av==bv
   else:
    with np.errstate(invalid='ignore'):ok=(av==bv)|(np.abs(av-bv)<=1e-12+1e-9*np.abs(bv))
    if key=='memory':ok[2::3]=av[2::3]==bv[2::3]
   if not np.all(ok):
    n=int(np.flatnonzero(~ok)[0]);raise AssertionError((str(a),str(b),'callback',i,'field',key,'flat',n,'actual',av[n],'reference',bv[n],'hex',hex(int(av.view(np.uint64)[n])),hex(int(bv.view(np.uint64)[n]))))
   finite=np.isfinite(av)&np.isfinite(bv)
   maxima[key]=max(maxima.get(key,0),float(np.max(np.abs(av[finite]-bv[finite]),initial=0)))
 result=dict(callbacks=len(ma),elements=elements,byte_identical=exact,max_abs=maxima)
 if exact:
  result['payload_sha256']=[hashlib.sha256(path.with_suffix('.bin').read_bytes()).hexdigest() for path in (a,b)]
  assert result['payload_sha256'][0]==result['payload_sha256'][1],('whole payload differs',str(a),str(b))
 return result
summary={}
for name in ('clear','obstacle','continuous','narrow'):
 source=json.loads((base/'docs/handover/vectors'/f'{name if name!="narrow" else "obstacle"}.json').read_text())
 if name=='continuous':
  n=120;radius=10.;speed=4.;wall=2.
  frames=[dict(state=row['state'],obstacles=row['obstacles'],noise=source['noise'][i],time=i*.025,shift=i>0 and i%2==0,steer_now=0.) for i,row in enumerate(source['steps'])]
 else:
  spec=source['track_input'];n=spec['theta_count'];radius=spec['radius'];speed=spec['speed'];wall=spec['boundary'];inp=source['input']
  assert not np.any(inp['previous_u']) and not np.any(inp['previous_control'])
  frames=[dict(state=inp['state'],obstacles=inp['obstacles'],noise=source['noise'],time=0.,shift=inp['shift'],steer_now=inp['steer_now'])]
 theta=np.linspace(0,2*np.pi,n,endpoint=False)
 data=dict(params=source['params'],track=dict(x=(radius*np.cos(theta)).tolist(),y=(radius*np.sin(theta)).tolist(),v=[speed]*n,l=[wall]*n,r=[wall]*n),frames=frames)
 if name=='narrow':
  data['track']['l']=[.6]*n;data['track']['r']=[1.3]*n
  base_frame=frames[0]
  boxes=[[4.,4.3,-.05,.25,0.,0.],[5.5,5.8,-1.05,-.75,0.,0.],[6.,6.3,-.35,-.05,0.,0.]]
  data['frames']=[dict(base_frame,obstacles=boxes if i not in (2,5) else [],time=i*.025,shift=i>0 and i%2==0) for i in range(7)]
 input_path=dest/f'{name}_input.json';input_path.write_text(json.dumps(data))
 for label,exe in [('old',old),('new',new)]:subprocess.run([exe,str(input_path),str(dest/f'{name}_{label}'),'off'],check=True)
 summary[name+'_off']=compare(dest/f'{name}_old',dest/f'{name}_new',True);print(name,'OFF PASS',summary[name+'_off']['elements'],flush=True)
 for mode in ('y','yclip'):
  actual=dest/f'{name}_{mode}_cpp';expected=dest/f'{name}_{mode}_python'
  subprocess.run([new,str(input_path),str(actual),mode],check=True);reference(data,expected,mode)
  summary[name+'_'+mode]=compare(actual,expected,False);print(name,mode,'REAL A/B vs Python PASS',flush=True)
 (dest/'summary.json').write_text(json.dumps(summary,indent=2))
print(json.dumps({k:{f:v[f] for f in ('callbacks','elements','byte_identical')} for k,v in summary.items()},indent=2))
