"""Header-time aligned, bounded-bracket analysis; retain failed attempts."""
import argparse,csv,json,math,re
from pathlib import Path
import numpy as np

def stats(x):
 x=np.asarray(x,dtype=float);x=x[np.isfinite(x)]
 return dict(n=len(x),rmse=float(np.sqrt(np.mean(x*x))) if len(x) else None,p95_abs=float(np.quantile(np.abs(x),.95)) if len(x) else None,max_abs=float(np.max(np.abs(x))) if len(x) else None)
def read_signals(path):
 groups={}
 if not path.exists():return groups
 for r in csv.DictReader(path.open()):
  for k in ['receipt_ns','stamp_ns','x','y','yaw','v','wz','count']:r[k]=float(r[k]) if r[k] else math.nan
  groups.setdefault(r['kind'],[]).append(r)
 return groups

def align(measured,gt,fields,start,end):
 g=sorted({r['stamp_ns']:r for r in gt if r['stamp_ns']>0}.values(),key=lambda r:r['stamp_ns'])
 if len(g)<2:return [],[]
 t=np.asarray([r['stamp_ns']*1e-9 for r in g]);errors=[];times=[]
 for r in measured:
  ts=r['stamp_ns']*1e-9
  if ts<start or ts>end:continue
  i=int(np.searchsorted(t,ts,side='right'))
  if i==0 or i==len(g) or ts-t[i-1]>.05 or t[i]-ts>.05 or t[i]<=t[i-1]:continue
  f=(ts-t[i-1])/(t[i]-t[i-1]);values=[]
  for field in fields:
   a=g[i-1][field];b=g[i][field]
   if field=='yaw':delta=math.atan2(math.sin(b-a),math.cos(b-a));v=r[field]-(a+f*delta);v=math.atan2(math.sin(v),math.cos(v))
   else:v=r[field]-(a+f*(b-a))
   values.append(v)
  if all(math.isfinite(x) for x in values):errors.append(values);times.append(ts)
 return errors,times

def analyze(out):
 out=Path(out);monitor=Path(str(out)+'-monitor');groups=read_signals(monitor/'signals.csv');run=json.loads((out/'run.json').read_text()) if (out/'run.json').exists() else {}
 race_files=sorted(out.glob('race_result_*.json'));race=json.loads(race_files[-1].read_text()) if race_files else {}
 drive=groups.get('drive',[]);moving=[r for r in drive if r['v']>.1]
 start=moving[0]['stamp_ns']*1e-9 if moving else math.inf;end=drive[-1]['stamp_ns']*1e-9 if drive else -math.inf
 result=dict(run=out.name,reason=run.get('reason','setup_error'),laps_completed=race.get('laps_completed',0),collisions=race.get('collisions'),collision_events=race.get('collision_events',[]),best_lap=race.get('best_lap'),laps=race.get('laps',[]),window_header_seconds=[start,end] if moving else None,alignment='linear GT interpolation; both bracketing GT samples <=50ms; circular yaw; map origins as published; no lag optimization',signal_counts={k:len(v) for k,v in groups.items()},errors={})
 for kind,truth,fields in [('pf','gt_pose',['x','y','yaw']),('model','gt_odom',['v']),('ekf','gt_odom',['v'])]:
  e,t=align(groups.get(kind,[]),groups.get(truth,[]),fields,start,end)
  if fields==['v']:result['errors'][kind]=stats([x[0] for x in e])
  else:result['errors'][kind]=dict(position=stats([math.hypot(x[0],x[1]) for x in e]),yaw=stats([x[2] for x in e]))
 race_log=(out/'race.log').read_text() if (out/'race.log').exists() else ''
 collision_clocks=[float(x) for x in re.findall(r'\[(\d+\.\d+)\] \[scorer\]: (?:wall|obstacle) collision',race_log)]
 if collision_clocks and moving:
  cutoff=min(collision_clocks);result['collision_ros_log_time']=cutoff;result['pre_collision_errors']={}
  for kind,truth,fields in [('pf','gt_pose',['x','y','yaw']),('model','gt_odom',['v']),('ekf','gt_odom',['v'])]:
   e,_=align(groups.get(kind,[]),groups.get(truth,[]),fields,start,cutoff)
   result['pre_collision_errors'][kind]=stats([x[0] for x in e]) if fields==['v'] else dict(position=stats([math.hypot(x[0],x[1]) for x in e]),yaw=stats([x[2] for x in e]))
  result['per_second_before_collision']=[]
  for second in range(math.ceil(cutoff-start)):
   e,_=align(groups.get('pf',[]),groups.get('gt_pose',[]),['x','y','yaw'],start+second,min(start+second+1,cutoff))
   result['per_second_before_collision'].append(dict(second=second,pf_position=stats([math.hypot(x[0],x[1]) for x in e])))
 if len(drive)>1:
  t=np.array([r['receipt_ns']*1e-9 for r in drive]);result['drive_hz']=(len(t)-1)/(t[-1]-t[0]);result['drive_interval_p95_ms']=float(np.quantile(np.diff(t)*1000,.95))
 trace=out/'trace.csv'
 if trace.exists():
  rows=list(csv.DictReader(trace.open()));v=[float(r['callback_ms']) for r in rows if r.get('callback_ms')]
  result['callback_ms']=dict(n=len(v),p50=float(np.quantile(v,.5)),p95=float(np.quantile(v,.95)),max=max(v)) if v else None
  result['observed_obstacle_counts']=sorted(set(int(r['n_obs']) for r in rows if r.get('n_obs')))
 manifest=monitor/'manifest.json'
 if manifest.exists():result['trial']=json.loads(manifest.read_text())
 return result
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('runs',nargs='+');p.add_argument('--out',required=True);a=p.parse_args();result=[analyze(x) for x in a.runs];Path(a.out).write_text(json.dumps(result,indent=2,allow_nan=False)+'\n');print(json.dumps(result,indent=2,allow_nan=False))
