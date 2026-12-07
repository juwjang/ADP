"""Offline error audit, with explicit whole-run and pre-collision windows."""
import csv,json,math,sys,collections,bisect
from pathlib import Path
sys.path.insert(0,'/tools')
from analyze import align,stats

def analyze(root,name):
 m=root/(name+'-monitor');rows=list(csv.DictReader((m/'signals.csv').open()));groups=collections.defaultdict(list);dropped=collections.Counter();totals=collections.Counter()
 for r in rows:
  k=r['kind'];totals[k]+=1;receipt=int(r['receipt_ns']);now=int(r['receipt_ros_ns']);stamp=int(r['stamp_ns']);lag=(now-stamp)/1e9
  if stamp<=0 or lag<-.02 or lag>.2:dropped[k]+=1;continue
  for f in ('x','y','yaw','v','wz','count'):r[f]=float(r[f]) if r[f] else math.nan
  r['stamp_ns']=stamp-(now-receipt);r['receipt_ns']=receipt;groups[k].append(r)
 moving=[r for r in groups['drive'] if r['v']>.1];start=moving[0]['receipt_ns']/1e9;end=groups['drive'][-1]['receipt_ns']/1e9
 events=[json.loads(s) for s in (m/'events.jsonl').read_text().splitlines()];collisions=[e for e in events if e['data'] not in ('none','') and e['receipt_steady_ns']/1e9>=start]
 cutoff=min([end]+[e['receipt_steady_ns']/1e9 for e in collisions]);windows={}
 for label,b in [('whole_drive',end),('pre_collision',cutoff)]:
  out={}
  for kind,truth,fields in [('pf','gt_pose',['x','y','yaw']),('ekf','gt_odom',['v']),('model','gt_odom',['v'])]:
   errors,_=align(groups[kind],groups[truth],fields,start,b)
   out[kind]=stats([e[0] for e in errors]) if fields==['v'] else {'position':stats([math.hypot(e[0],e[1]) for e in errors]),'yaw':stats([e[2] for e in errors])}
  windows[label]={'duration_s':b-start,'errors':out}
 tf=[(int(r['receipt_ros_ns'])-int(r['stamp_ns']))/1e6 for r in csv.DictReader((m/'tf.csv').open()) if r['parent']=='map' and r['child']=='laser'];valid=sorted(x for x in tf if -20<=x<=200)
 # Histories near each stale episode: recorder receipt gaps, not publisher internals.
 gaps={}
 for k in ('imu','ekf','pf','control_pose','drive'):
  v=[r for r in rows if r['kind']==k];pairs=[]
  for a,b in zip(v,v[1:]):
   ta=int(a['receipt_ns'])/1e9;tb=int(b['receipt_ns'])/1e9
   if start<=tb<=end and tb-ta>.1:pairs.append({'start_s':ta-start,'end_s':tb-start,'gap_ms':(tb-ta)*1000})
  gaps[k]=pairs
 return {'id':name,'method':'header - (ROS receipt - monotonic receipt); reject lag outside [-20,200]ms; GT brackets <=50ms; no online changes','excluded':{k:{'n':dropped[k],'total':n,'ratio':dropped[k]/n} for k,n in totals.items()},'windows':windows,'collision_events':collisions[:3],'input_gaps_over100ms':gaps,'tf_recorder_age':{'scope':'whole lifetime, not Perception lookup age','total':len(tf),'excluded':len(tf)-len(valid),'p95_ms':valid[round(.95*(len(valid)-1))] if valid else None,'max_ms':max(valid) if valid else None}}
if __name__=='__main__':
 root=Path(sys.argv[1]);out=Path(sys.argv[2]);out.write_text(json.dumps([analyze(root,n) for n in sys.argv[3:]],indent=2,allow_nan=False)+'\n')