"""Run one frozen isolated diagnostic trial; never touches official containers or gate."""
import argparse,hashlib,json,os,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('id');p.add_argument('--manifest',type=Path,default=HERE/'isolation_manifest.json');p.add_argument('--root',type=Path,default=Path('/home/user/adp-final-followup-20261208'));a=p.parse_args()
manifest=json.loads(a.manifest.read_text());trial=next(t for t in manifest['trials'] if t['id']==a.id);root=a.root.resolve();name='adp-final-followup-20261208'
def run(*args):subprocess.run(args,check=True)
state=json.loads(subprocess.check_output(['docker','inspect',name]))[0]
assert state['Config']['Labels'].get('adp.final.owner')=='20261208'
assert state['Image']=='sha256:fcb5c931246928a30ef3a70a2a6f5dbaa53acd6ec8d199513033320b2b2ca96d'
assert {m['Destination']:m['Source'] for m in state['Mounts']}['/repair']==str(root)
assert not (root/'experiments'/a.id).exists() and not (root/'experiments'/(a.id+'-monitor')).exists()
if state['State']['Running']:
 procs=subprocess.check_output(['docker','exec',name,'ps','-eo','args'],text=True)
 assert '/tools/experiment.py' not in procs and '/tools/run_trial.py' not in procs and 'timer_probe.py --' not in procs
time_state=subprocess.run(['systemctl','is-active','systemd-timesyncd'],text=True,capture_output=True).stdout.strip()
assert time_state in ('active','inactive')
if manifest.get('expected_timesyncd'):assert time_state==manifest['expected_timesyncd']
(root/'experiments'/(a.id+'-host-time.json')).write_text(json.dumps({'timesyncd_active':time_state,'manifest_sha256':hashlib.sha256(a.manifest.read_bytes()).hexdigest(),'trial':trial},indent=2))
run('docker','restart','--timeout','5',name)
run('docker','exec',name,'python3','/tools/restore_candidate.py')
run('docker','exec',name,'python3','/public/configure_pf.py','apply')
run('docker','exec',name,'env','ADP_FINAL_TEST_ONLY=1','python3','/tools/install_probe.py')
cmd=['docker','exec',name,'env','-u','LD_PRELOAD','-u','ADP_PF_SEED']
if trial['pf_seed'] is not None:cmd+=['ADP_PF_SEED='+str(trial['pf_seed'])]
cmd+=['python3','/tools/experiment.py',a.id,'--seed',str(trial.get('mppi_seed',2)),'--hypothesis','initial_acceleration_readonly_instrumentation']
if trial['relay']:cmd+=['--relay']
completed=subprocess.run(cmd)
summary_file=root/'experiments'/(a.id+'-summary.json')
if not summary_file.exists():raise SystemExit('No summary; preserve attempt logs and diagnose')
s=json.loads(summary_file.read_text());print(json.dumps({k:s.get(k) for k in ('id','reason','laps_completed','collisions')}))
raise SystemExit(0 if s.get('reason')=='laps_done' and s.get('laps_completed')==3 and s.get('collisions',{}).get('total')==0 else 2)