"""Verify every actual attempt against frozen manifests and publish compact results."""
import argparse,hashlib,json,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--root',type=Path,default=Path('/home/user/adp-final-followup-20261208'));a=p.parse_args();root=a.root
timing={x['id']:x for x in json.loads((HERE/'timing_audit.json').read_text())} if (HERE/'timing_audit.json').exists() else {}
analyses={x['id']:x for file in ('isolation-initial.json','validation-initial.json') if (root/file).exists() for x in json.loads((root/file).read_text())};out=[]
fingerprints=json.loads((root/'instrumentation/fingerprints.json').read_text());protected=json.loads((HERE.parent/'baseline-repair/environment_manifest.json').read_text())
for phase,file in [('isolation','isolation_manifest.json'),('validation','validation_manifest.json')]:
 manifest=json.loads((HERE/file).read_text())
 for trial in manifest['trials']:
  n=trial['id'];sf=root/'experiments'/(n+'-summary.json')
  if not sf.exists():out.append({**trial,'phase':phase,'reason':'not_run','validated':False});continue
  host=json.loads((root/'experiments'/(n+'-host-time.json')).read_text())
  assert host['manifest_sha256']==hashlib.sha256((HERE/file).read_bytes()).hexdigest()
  assert host['trial']==trial
  assert host['timesyncd_active']==manifest.get('expected_timesyncd','active')
  s=json.loads(sf.read_text());run=json.loads((root/'experiments'/n/'run.json').read_text());assert s['reason']==run['reason']
  x=analyses.get(n);row={**trial,'phase':phase,'reason':s['reason'],'laps_completed':s['laps_completed'],'laps':s['laps'],'collisions':s['collisions'],'validated':False}
  if x and 'parameters' in x:
   params=x['parameters'];mp=params['mppi_racer'];pf=params['particle_filter'];ekf=params['ekf_filter_node']
   assert (mp['samples'],mp['horizon'],mp['gap_close'],mp['bounds_margin'],mp['seed'])==(1024,30,.05,.08,trial.get('mppi_seed',2))
   assert (pf['max_particles'],pf['range_method'],pf['motion_dispersion_x'],pf['motion_dispersion_y'],pf['motion_dispersion_theta'])==(1000,'rm',.02,.01,.1)
   assert params['speed_scaler']['global_limit']==.7 and ekf['imu0']==('/b_noise/imu' if trial['relay'] else '/vesc/sensors/imu/raw')
   assert run['map']=='berlin' and run['obstacles']==0 and run['pose_source']=='pf' and run['laps']==3
   assert x['graph']['single_drive'] and x['graph']['gt_free'] and (not trial['relay'] or x['graph']['relay_ekf'])
   assert x['pf_seed']['seed']==trial['pf_seed']
   for path,sha in s['files'].items():
    if path in protected['protected_files']['original']:assert sha==protected['protected_files']['original'][path]
    if '/site-packages/particle_filter/particle_filter.py' in path:assert sha==fingerprints['pf']['instrumented_sha256']
    if '/site-packages/state_estimation/speed_estimator.py' in path:assert sha==fingerprints['speed']['instrumented_sha256']
   for rel,info in protected['runtime_comparison'].items():
    path='/'+rel
    if path in s['files'] and path not in ('/home/misys/forza_ws/race_stack/install/particle_filter/lib/python3.10/site-packages/particle_filter/particle_filter.py','/home/misys/forza_ws/race_stack/install/state_estimation/lib/python3.10/site-packages/state_estimation/speed_estimator.py'):
     assert s['files'][path]==info['successful_sha256'],path
   racepaths=list((root/'experiments'/n).glob('race_result_*.json'));assert len(racepaths)==1;race=json.loads(racepaths[0].read_text());assert race['collisions']==s['collisions'] and race['laps_completed']==s['laps_completed']
   row.update(validated=True,first_drive_captured=x['recorder_first_drive_captured'],first_drive_model_consumed=x['first_drive_model_consumed'],stop_samples=x['stop_samples'],clock_steps=x['clock_steps'],initial_pf=x['initial_pf'],initial_diagnostics=x['initial_diagnostics'],pre_collision_or_finish=x['pre_collision_or_finish'],callback_ms=x['callback_ms'],graph=x['graph'],rng_before=x['pf_seed']['rng_state_sha256'],rng_after_constructor=x['pf_initialized']['rng_state_sha256'])
   row['diagnostic_details']={k:x[k] for k in ('initial_ekf','initial_model','initial_motion_actions','initial_speed_correction','initial_state_before_drive','critical_pf_events','input_gaps_over100ms','clock_exclusions','recorder_ready_lead_s')}
   row['raw_evidence_sha256']=x['sha256']
   row['driving_clock_steps']=[z for z in x['clock_steps'] if 0<=z['from_start_s']<=x['pre_collision_or_finish']['duration_s']]
   row['environment_clean']=not row['driving_clock_steps'] and not any(x['input_gaps_over100ms'].values())
   row['forward_step_confounded']=any(z['step_ms']>100 for z in row['driving_clock_steps'])
  if n in timing:
   row['timing_audit']={k:timing[n][k] for k in ('imu_pairs','streams','stop_episodes')}
   if trial['relay']:
    assert timing[n]['imu_pairs']['pairs']>0 and timing[n]['imu_pairs']['max_abs_wz_difference']==0
  row['summary_sha256']=hashlib.sha256(sf.read_bytes()).hexdigest();out.append(row)
zeros=[x for x in out if x['phase']=='validation' and x['relay']]
pass_zero=len(zeros)==3 and all(x['reason']=='laps_done' and x['laps_completed']==3 and x['collisions']['total']==0 and x['validated'] for x in zeros)
result={'attempts':out,'zero_three_seed_passed':pass_zero,'zero_time_clean':all(x.get('environment_clean',False) for x in zeros),'development_resume_ready':pass_zero and all(x.get('environment_clean',False) for x in zeros),'validated_field_meaning':'Configuration, graph and race evidence verified; does not imply clean timing or causal validity','noise_trials':0,'duplicate_matrix_authorized':False,'pf_seed_policy':'Uncontrolled first2, fixed101 thereafter; same seed does not fix callback count/order','counts':{k:sum(x['reason']==k for x in out) for k in ('laps_done','collision','setup_error','not_run')}}
(HERE/'results.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items() if k!='attempts'}))