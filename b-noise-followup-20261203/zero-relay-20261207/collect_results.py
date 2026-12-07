"""Collect every attempt and check completed runs against frozen baseline settings."""
import argparse,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('evidence',type=Path);p.add_argument('out',type=Path);a=p.parse_args()
here=Path(__file__).resolve().parent
manifest=json.loads((here/'manifest.json').read_text());trials=list(manifest['trials']);trials.insert(3,{'id':'zr1207-s2-direct-r1','seed':2,'relay':False})
audits={x['id']:x for x in json.loads((here/'new_audit.json').read_text())};attempts=[]
meta=json.loads((here.parent/'baseline-repair/environment_manifest.json').read_text())
for trial in trials:
 n=trial['id'];folder=a.evidence/n;summary=json.loads((a.evidence/(n+'-summary.json')).read_text());run=json.loads((folder/'run.json').read_text());assert summary['reason']==run['reason']
 row={**trial,'reason':run['reason'],'started':run['seconds'] is not None,'laps':summary['laps'],'laps_completed':summary['laps_completed'],'collisions':summary['collisions'],'wrapper':'public reproduce.sh','exception':(folder/'exception.txt').read_text() if (folder/'exception.txt').exists() else None}
 if row['started']:
  audit=audits[n];params=audit['parameters'];mp=params['mppi_racer'];pf=params['particle_filter'];graph=audit['graph']
  assert (mp['samples'],mp['horizon'],mp['gap_close'],mp['bounds_margin'],mp['seed'])==(1024,30,.05,.08,trial['seed'])
  assert (pf['max_particles'],pf['range_method'],pf['motion_dispersion_x'],pf['motion_dispersion_y'],pf['motion_dispersion_theta'])==(1000,'rm',.02,.01,.1)
  assert params['speed_scaler']['global_limit']==.7
  assert params['ekf_filter_node']['imu0']==('/b_noise/imu' if trial['relay'] else '/vesc/sensors/imu/raw')
  assert graph['single_drive'] and graph['gt_free'] and (not trial['relay'] or graph['ekf_relay_subscribed'])
  assert run['obstacles']==0 and run['laps']==3 and run['pose_source']=='pf' and run['map']=='berlin'
  for path,sha in summary['files'].items():
   key=path.lstrip('/')
   if key in meta['runtime_comparison']:assert sha==meta['runtime_comparison'][key]['successful_sha256'],path
   if path in meta['protected_files']['original']:assert sha==meta['protected_files']['original'][path],path
  races=list(folder.glob('race_result_*.json'));assert len(races)==1
  race=json.loads(races[0].read_text());assert race['laps_completed']==summary['laps_completed'] and race['collisions']==summary['collisions']
  row['validated']=True;row['stop_samples']=audit['stop_samples'];row['active_clock_steps']=sum(x['from_start_s']>=0 for x in audit['clock_steps'])
 else:row['validated']=False
 row['evidence_sha256']={str(f.relative_to(a.evidence)):hashlib.sha256(f.read_bytes()).hexdigest() for f in [folder/'run.json',a.evidence/(n+'-summary.json'),a.evidence/(n+'-monitor')/'manifest.json']}
 attempts.append(row)
streak=best=0
for trial in attempts:
 if trial['relay']:
  streak=streak+1 if trial['reason']=='laps_done' and trial['laps_completed']==3 and trial['collisions']['total']==0 else 0
  best=max(best,streak)
result={'all_attempts':len(attempts),'started':sum(x['started'] for x in attempts),'completed':sum(x['reason']=='laps_done' for x in attempts),'collisions':sum(x['reason']=='collision' for x in attempts),'setup_failures':sum(not x['started'] for x in attempts),'zero_relay_consecutive_three_passed':best>=3,'longest_zero_success_streak':best,'noise_trials':0,'gate_changed':False,'pf_seed_controlled':False,'attempts':attempts}
a.out.write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='attempts'}))