"""Offline initial-acceleration audit, anchored to the first emitted drive trace."""
import argparse,bisect,collections,csv,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,'/tools')
from analyze import align,stats

def read_jsonl(p):return [json.loads(x) for x in p.read_text().splitlines() if x.strip()]
def distribution(v):
 v=sorted(v)
 return {'n':len(v),'mean':sum(v)/len(v) if v else None,'min':v[0] if v else None,'p50':v[max(0,math.ceil(len(v)*.5)-1)] if v else None,'p95':v[max(0,math.ceil(len(v)*.95)-1)] if v else None,'max':v[-1] if v else None}
def audit(root,name):
 folder=root/name;m=root/(name+'-monitor');summary=json.loads((root/(name+'-summary.json')).read_text())
 result={'id':name,'reason':summary['reason'],'laps':summary.get('laps'),'laps_completed':summary.get('laps_completed'),'collisions':summary.get('collisions')}
 if not (folder/'trace.csv').exists():result['exception']=(folder/'exception.txt').read_text() if (folder/'exception.txt').exists() else 'no trace';return result
 trace=list(csv.DictReader((folder/'trace.csv').open()));pf=read_jsonl(m/'pf_internal.jsonl');speed=read_jsonl(m/'speed_internal.jsonl');rows=list(csv.DictReader((m/'signals.csv').open()))
 first=next(x for x in trace if float(x['speed'])>.1);first_stamp=float(first['t']);commands=[x for x in speed if x['event']=='drive_consumed'];matches=[x for x in commands if abs(x['stamp_ns']/1e9-first_stamp)<.00011 and abs(x['speed']-float(first['speed']))<1e-5]
 result['first_trace_stamp_s']=first_stamp;result['first_drive_model_consumed']=bool(matches)
 if not matches:result['analysis_incomplete']='first emitted drive missing from speed-model callback diagnostics';return result
 anchor=matches[0];start=(first_stamp*1e9-(anchor['wall_ns']-anchor['mono_ns']))/1e9
 result['time_origin']='first emitted drive header mapped by its matching speed-model receipt wall-minus-monotonic offset; approx0.1ms trace precision'
 rawdrive=[x for x in rows if x['kind']=='drive'];result['recorder_first_drive_captured']=bool(rawdrive and abs(int(rawdrive[0]['stamp_ns'])/1e9-first_stamp)<.00011)
 result['recorder_ready_lead_s']=(start*1e9-json.loads((m/'recorder_ready.json').read_text())['steady_ns'])/1e9
 result['trace_commands']=len(trace);result['recorder_drive_messages']=len(rawdrive);result['speed_consumed_commands']=len(commands)
 groups=collections.defaultdict(list);excluded=collections.Counter();totals=collections.Counter();steps=[];previous=None
 for row in rows:
  kind=row['kind'];totals[kind]+=1;receipt=int(row['receipt_ns']);now=int(row['receipt_ros_ns']);stamp=int(row['stamp_ns']);offset=now-receipt
  if previous is not None and abs(offset-previous)>20e6:steps.append({'from_start_s':receipt/1e9-start,'step_ms':(offset-previous)/1e6})
  previous=offset
  if stamp<=0 or not -.02<=(now-stamp)/1e9<=.2:excluded[kind]+=1;continue
  for f in ('x','y','yaw','v','wz','count','vy'):row[f]=float(row[f]) if row.get(f) else math.nan
  row['stamp_ns']=stamp-offset;row['receipt_ns']=receipt;groups[kind].append(row)
 events=read_jsonl(m/'events.jsonl');crash=next((x['receipt_steady_ns']/1e9 for x in events if x['data'] not in ('none','') and x['receipt_steady_ns']/1e9>=start),None)
 end=min(start+3,crash if crash is not None else start+3);result['collision_from_first_drive_s']=crash-start if crash else None
 result['initial_window_s']=end-start;result['clock_steps']=steps;result['clock_exclusions']={k:{'n':excluded[k],'total':v,'ratio':excluded[k]/v} for k,v in totals.items()}
 errors,times=align(groups['pf'],groups['gt_pose'],['x','y','yaw'],start,end);pos=[math.hypot(e[0],e[1]) for e in errors]
 result['initial_pf']={'position':stats(pos),'yaw':stats([e[2] for e in errors]),'first_position_over02_s':next((t-start for t,e in zip(times,pos) if e>.2),None),'first_yaw_over01_s':next((t-start for t,e in zip(times,errors) if abs(e[2])>.1),None)}
 full_end=crash if crash is not None else max(x['receipt_ns']/1e9 for x in groups['drive'])
 full_e,full_t=align(groups['pf'],groups['gt_pose'],['x','y','yaw'],start,full_end);full_pos=[math.hypot(x[0],x[1]) for x in full_e]
 result['pre_collision_or_finish']={'duration_s':full_end-start,'position':stats(full_pos),'yaw':stats([x[2] for x in full_e]),'first_position_over05_s':next((t-start for t,v in zip(full_t,full_pos) if v>.5),None),'first_yaw_over02_s':next((t-start for t,v in zip(full_t,full_e) if abs(v[2])>.2),None)}
 result['per_second_to_collision_or_finish']=[{'second':i,'pf_position':stats([v for t,v in zip(full_t,full_pos) if start+i<=t<start+i+1])} for i in range(math.ceil(full_end-start))]
 result['critical_pf_events']=[{**x,'from_s':x['mono_ns']/1e9-start} for x in pf if (x['event']=='uniform_reset' or (x['event']=='sensor_weights' and (x['weights']['sum']==0 or x['weights']['nonfinite']))) and start<=x['mono_ns']/1e9<=full_end][:50]
 result['input_gaps_over100ms']={}
 for kind in ('imu','noisy_imu','ekf','pf','control_pose','drive'):
  stream=groups[kind];result['input_gaps_over100ms'][kind]=[{'from_s':b['receipt_ns']/1e9-start,'gap_ms':(b['receipt_ns']-a['receipt_ns'])/1e6} for a,b in zip(stream,stream[1:]) if start<=b['receipt_ns']/1e9<=full_end and b['receipt_ns']-a['receipt_ns']>1e8]
 result['initial_error_bins']=[]
 for i in range(30):
  a=start+i*.1;b=min(a+.1,end)
  if a>=end:break
  values=[e for t,e in zip(times,pos) if a<=t<b];result['initial_error_bins'].append({'from_s':i*.1,'pf_position':stats(values)})
 for kind in ('ekf','model'):
  e,_=align(groups[kind],groups['gt_odom'],['v','wz'],start,end);result['initial_'+kind]={'vx_error':stats([x[0] for x in e]),'wz_error':stats([x[1] for x in e])}
 selected=[x for x in pf if start<=x['mono_ns']/1e9<=end];updates=[x for x in selected if x['event']=='update_end'];begins=[x for x in selected if x['event']=='mcl_begin'];sensors=[x for x in selected if x['event']=='sensor_weights'];resets=[x for x in pf if x['event']=='uniform_reset']
 result['pf_seed']=pf[0];result['pf_initialized']=next((x for x in pf if x['event']=='initialized'),None)
 result['initial_diagnostics']={'updates':len(updates),'resamples':sum(x['event']=='resample' for x in selected),'uniform_resets':sum(x['event']=='uniform_reset' for x in selected),'first_uniform_reset_s':resets[0]['mono_ns']/1e9-start if resets else None,'zero_raw_weight_sums':sum(x['weights']['sum']==0 for x in sensors),'nonfinite_raw_weight_events':sum(x['weights']['nonfinite']>0 for x in sensors),'ess':distribution([x['weights']['ess'] for x in updates if x['weights']['ess'] is not None]),'update_duration_ms':distribution([x['duration_ms'] for x in updates]),'scan_receipt_age_ms':distribution([(x['mono_ns']-x['scan_receipt_ns'])/1e6 for x in begins if x['scan_receipt_ns'] is not None]),'used_scan_seq_count':len(set(x['scan_seq'] for x in begins))}
 result['initial_state_before_drive']=next((x for x in reversed(pf) if x['event']=='update_end' and x['mono_ns']/1e9<start),None)
 result['initial_motion_actions']=[{'from_s':x['mono_ns']/1e9-start,'odom_seq':x['odom_seq'],'scan_seq':x['scan_seq'],'action':x['action']} for x in begins if x['mono_ns']/1e9-start<.5]
 corrections=[x for x in speed if x['event']=='speed_tick' and x['applied'] and start<=x['mono_ns']/1e9<=end]
 result['initial_speed_correction']={'step':distribution([x['pf_correction'] for x in corrections]),'vpf':distribution([x['pf_speed'] for x in corrections if x['pf_speed'] is not None]),'first_half_second':[{**x,'from_s':x['mono_ns']/1e9-start} for x in corrections if x['mono_ns']/1e9-start<.5]}
 result['stop_samples']=sum(x['stop']=='1' for x in trace);result['callback_ms']=summary.get('callback_ms');result['scan_counters_lifetime']=summary.get('scan_counters_lifetime');result['parameters']=json.loads((m/'parameters.json').read_text())
 active=[x for x in json.loads((m/'graph.json').read_text()) if start<=x['receipt_ns']/1e9<=full_end];forbidden={'mppi_racer','particle_filter','ekf_filter_node','speed_estimator','detect','frenet_odom_republisher'}
 result['graph']={'active_snapshots':len(active),'single_drive':bool(active) and all([y['node'] for y in x['topics']['/drive']['publishers']]==['mppi_racer'] for x in active),'gt_free':bool(active) and all(not {y['node'] for y in x['topics'][t]['subscribers']}&forbidden for x in active for t in ('/car_state/pose_GT','/car_state/odom_GT')),'relay_ekf':bool(active) and all('ekf_filter_node' in [y['node'] for y in x['topics']['/b_noise/imu']['subscribers']] for x in active)}
 result['sha256']={str(x.relative_to(root)):hashlib.sha256(x.read_bytes()).hexdigest() for x in (m/'pf_internal.jsonl',m/'speed_internal.jsonl',m/'signals.csv',folder/'trace.csv',folder/'run.json')}
 return result
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('root',type=Path);p.add_argument('out',type=Path);p.add_argument('ids',nargs='+');a=p.parse_args();result=[audit(a.root,n) for n in a.ids];a.out.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
 for x in result:print(json.dumps({k:x.get(k) for k in ('id','reason','recorder_first_drive_captured','first_drive_model_consumed','initial_pf','initial_diagnostics','stop_samples')}))