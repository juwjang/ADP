"""Offline timing/relay audit; preserves row order and rejects ambiguous IMU pairs."""
import argparse,collections,csv,json,math,hashlib,bisect
from pathlib import Path

def quant(v):
 v=sorted(v)
 return {'n':len(v),**({k:v[min(len(v)-1,round(q*(len(v)-1)))] for k,q in [('p50',.5),('p95',.95),('p99',.99),('max',1)]} if v else {})}
def audit(root,name):
 m=root/(name+'-monitor');d=root/name
 rows=list(csv.DictReader((m/'signals.csv').open()));g=collections.defaultdict(list)
 for x in rows:
  for k in ('receipt_ns','receipt_ros_ns','stamp_ns'):x[k]=int(x[k])
  g[x['kind']].append(x)
 drives=[x for x in g['drive'] if float(x['v'])>.1];start=drives[0]['receipt_ns'];end=g['drive'][-1]['receipt_ns']
 steps=[]
 for a,b in zip(rows,rows[1:]):
  delta=(b['receipt_ros_ns']-b['receipt_ns'])-(a['receipt_ros_ns']-a['receipt_ns'])
  if abs(delta)>20e6:steps.append({'from_start_s':(b['receipt_ns']-start)/1e9,'offset_delta_ms':delta/1e6,'ros_backward':b['receipt_ros_ns']<a['receipt_ros_ns']})
 stats={}
 for kind,v in g.items():
  active=[x for x in v if start<=x['receipt_ns']<=end]
  delta=[(b['receipt_ns']-a['receipt_ns'])/1e6 for a,b in zip(active,active[1:])]
  stats[kind]={'n':len(v),'active_n':len(active),'first_from_drive_s':(v[0]['receipt_ns']-start)/1e9,'header_backwards':sum(b['stamp_ns']<a['stamp_ns'] for a,b in zip(v,v[1:])),'duplicate_headers':len(v)-len(set(x['stamp_ns'] for x in v)),'active_gap_ms':quant(delta),'active_hz':(len(active)-1)*1e9/(active[-1]['receipt_ns']-active[0]['receipt_ns']) if len(active)>1 else None}
 # Unique timestamp in each stream plus <=100ms receipt separation. Never overwrite duplicates.
 ix={k:collections.defaultdict(list) for k in ('imu','noisy_imu')}
 for k in ix:
  for x in g[k]:ix[k][x['stamp_ns']].append(x)
 pairs=[];ambiguous=0
 for stamp,vs in ix['imu'].items():
  ws=ix['noisy_imu'].get(stamp,[])
  if not ws:continue
  if len(vs)!=1 or len(ws)!=1 or abs(vs[0]['receipt_ns']-ws[0]['receipt_ns'])>1e8:ambiguous+=1;continue
  pairs.append((vs[0],ws[0]))
 trace=list(csv.DictReader((d/'trace.csv').open()));stops=[i for i,x in enumerate(trace) if x['stop']=='1'];episodes=[]
 # Trace stamp rounded to 0.1ms, match in monotonic sequence; do not sort system time.
 j=0;matched={}
 for i,t in enumerate(trace):
  for z in range(j,min(j+30,len(g['drive']))):
   x=g['drive'][z]
   if abs(x['stamp_ns']/1e9-float(t['t']))<.00011 and abs(float(x['v'])-float(t['speed']))<1e-5:
    matched[i]=x;j=z+1;break
 pose=g['control_pose'];pt=[x['receipt_ns'] for x in pose]
 for i in stops:
  if i and trace[i-1]['stop']=='1':continue
  last=i
  while last+1<len(trace) and trace[last+1]['stop']=='1':last+=1
  x=matched.get(i);event={'first_index':i,'samples':last-i+1,'resumed':last+1<len(trace),'callback_ms':float(trace[i]['callback_ms']),'state_x':trace[i]['x']}
  if x:
   t=x['receipt_ns'];pos=bisect.bisect_right(pt,t)-1
   event.update(from_start_s=(t-start)/1e9,recorder_pose_age_ms=(t-pt[pos])/1e6 if pos>=0 else None,nearest_clock_step_s=min((abs((t-start)/1e9-s['from_start_s']) for s in steps),default=None))
  episodes.append(event)
 summary=json.loads((root/(name+'-summary.json')).read_text());params=json.loads((m/'parameters.json').read_text())
 graphs=[x for x in json.loads((m/'graph.json').read_text()) if start<=x['receipt_ns']<=end]
 forbidden={'mppi_racer','particle_filter','ekf_filter_node','speed_estimator','detect','frenet_odom_republisher'}
 graphcheck={'samples':len(graphs),'single_drive':bool(graphs) and all([p['node'] for p in x['topics']['/drive']['publishers']]==['mppi_racer'] for x in graphs),'gt_free':bool(graphs) and all(not ({p['node'] for p in x['topics'][t]['subscribers']}&forbidden) for x in graphs for t in ('/car_state/pose_GT','/car_state/odom_GT')),'ekf_relay_subscribed':bool(graphs) and all('ekf_filter_node' in [p['node'] for p in x['topics']['/b_noise/imu']['subscribers']] for x in graphs)}
 result={'id':name,'result':{k:summary.get(k) for k in ('reason','laps_completed','laps','collisions','callback_ms','scan_counters_lifetime','errors')},'init':json.loads((d/'init_log.json').read_text()),'streams':stats,'clock_steps':steps,'stop_samples':len(stops),'stop_episodes':episodes,'trace_matched':len(matched),'trace_rows':len(trace),'first_drive_trace_to_recorder_s':g['drive'][0]['stamp_ns']/1e9-float(trace[0]['t']),'imu_pairs':{'method':'unique header timestamp in both streams, receipt distance <=100ms; duplicates excluded; recorder scheduling included','pairs':len(pairs),'ambiguous_keys':ambiguous,'unpaired_raw_rows':len(g['imu'])-len(pairs),'unpaired_relay_rows':len(g['noisy_imu'])-len(pairs),'max_abs_wz_difference':max((abs(float(a['wz'])-float(b['wz'])) for a,b in pairs),default=None),'receipt_difference_ms':quant([(b['receipt_ns']-a['receipt_ns'])/1e6 for a,b in pairs])},'graph':graphcheck,'parameters':params,'last_commands':[{k:x[k] for k in ('t','speed','steer','stop','shield','forced_stop','x','y')} for x in trace[-5:]],'sha256':{str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest() for p in [m/'signals.csv',d/'trace.csv',d/'run.json',m/'graph.json',m/'parameters.json']}}
 if (m/'relay.json').exists():result['relay']=json.loads((m/'relay.json').read_text())
 return result
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('output',type=Path);p.add_argument('ids',nargs='+');a=p.parse_args()
 out=[audit(a.root,n) for n in a.ids];a.output.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
 for x in out:print(x['id'],x['result']['reason'],'stops',x['stop_samples'],'steps',x['clock_steps'],'episodes',x['stop_episodes'])