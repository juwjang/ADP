"""Portable wrapper for authorized private inputs. Does not distribute course code."""
import argparse, hashlib, json, os, re, shutil, subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
META=json.loads((HERE/'environment_manifest.json').read_text())
OWNER='adp-baseline-repair-public-v1'
def run(*args,**kwargs):return subprocess.run(list(args),check=True,**kwargs)
def capture(*args):return subprocess.check_output(list(args),text=True).strip()
def needed(key):
 value=os.environ.get(key)
 if not value:raise SystemExit('Set '+key+' (see README.md)')
 return Path(value).expanduser().resolve()
def inspect(name):
 p=subprocess.run(['docker','inspect',name],text=True,capture_output=True)
 return json.loads(p.stdout)[0] if p.returncode==0 else None
def main():
 p=argparse.ArgumentParser();p.add_argument('id',nargs='?');p.add_argument('--seed',type=int,choices=[1,2,3],default=1);p.add_argument('--relay',action='store_true');p.add_argument('--check-only',action='store_true');p.add_argument('--restore-original',action='store_true');a=p.parse_args()
 bundle=needed('REPAIR_BUNDLE');kit=needed('KIT_DIR');output=needed('OUTPUT_ROOT')
 repo=HERE.parents[1]
 if output==repo or repo in output.parents:raise SystemExit('OUTPUT_ROOT must be outside the official repository')
 if output==bundle or bundle in output.parents or output in bundle.parents:raise SystemExit('OUTPUT_ROOT must not overlap the original REPAIR_BUNDLE')
 if capture('git','-C',str(kit),'rev-parse','HEAD')!=META['kit_sha']:raise SystemExit('KIT_DIR SHA mismatch')
 for rel,sha in META['private_inputs_sha256'].items():
  path=bundle/rel
  if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest()!=sha:raise SystemExit('Missing/mismatched authorized input: '+rel)
 image=os.environ.get('REPAIR_IMAGE',META['image_id'])
 if capture('docker','image','inspect',image,'--format','{{.Id}}')!=META['image_id']:raise SystemExit('Image differs from the verified local snapshot; not an equivalent replay')
 name=os.environ.get('REPAIR_CONTAINER','adp-baseline-repair-public')
 if not re.fullmatch(r'adp-baseline-repair-public[-a-zA-Z0-9_]*',name):raise SystemExit('Use dedicated adp-baseline-repair-public prefix')
 state=inspect(name)
 if state:
  if (state['Config'].get('Labels') or {}).get('adp.repair.owner')!=OWNER or state['Image']!=META['image_id']:raise SystemExit('Refusing to touch an unowned/different-image container')
  mounts={m['Destination']:m['Source'] for m in state['Mounts']}
  if mounts.get('/repair')!=str(output) or mounts.get('/kit')!=str(kit):raise SystemExit('Existing container mounts differ')
  if state['State']['Running']:
   procs=capture('docker','exec',name,'ps','-eo','args')
   if '/tools/experiment.py' in procs or '/tools/run_trial.py' in procs:raise SystemExit('Trial already running; will not interrupt it')
 if not a.restore_original:
  if not a.id or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*',a.id):raise SystemExit('Supply a new simple trial ID')
  if any((output/'experiments'/x).exists() for x in [a.id,a.id+'-monitor',a.id+'-summary.json']):raise SystemExit('Existing result: no overwrite')
 if a.check_only:
  print('Preflight passed: input hashes, image, kit SHA, output boundary and container ownership. No mutation or drive.');return
 if a.restore_original:
  if not state or not state['State']['Running']:raise SystemExit('Owned container must be running for restore')
  # Read-only mounted helper; only dedicated container PF/EKF config is restored.
  run('docker','exec',name,'python3','/public/configure_pf.py','restore');return
 output.mkdir(parents=True,exist_ok=True)
 for rel in META['private_inputs_sha256']:
  dest=output/rel;dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(bundle/rel,dest)
 (output/'experiments').mkdir(exist_ok=True)
 if state:run('docker','restart','--timeout','5',name)
 else:
  run('docker','run','-d','--name',name,'--label','adp.repair.owner='+OWNER,'--network','bridge','--ipc','private','--shm-size','1g','-v',str(kit)+':/kit:ro','-v',str(output)+':/repair','-v',str(output/'tools')+':/tools','-v',str(output/'experiments')+':/evidence','-v',str(HERE)+':/public:ro','--entrypoint','/bin/bash',image,'-lc','sleep infinity')
 run('docker','exec',name,'python3','/tools/restore_candidate.py')
 run('docker','exec',name,'python3','/public/configure_pf.py','apply')
 command=['docker','exec',name,'env','-u','LD_PRELOAD','-u','ADP_LOCAL_EPOCH_OFFSET_NS','python3','/tools/experiment.py',a.id,'--seed',str(a.seed),'--hypothesis','public_wrapper_saved_candidate_reproduction']
 if a.relay:command.append('--relay')
 run(*command)
 summary=json.loads((output/'experiments'/(a.id+'-summary.json')).read_text())
 if summary.get('reason') in ('setup_error','setup_failed','init_failed'):
  print(json.dumps({'result':summary['reason'],'id':a.id,'parameters_verified':False,'evidence':str(output/'experiments'/a.id)}))
  raise SystemExit(2)
 parameter_file=output/'experiments'/(a.id+'-monitor')/'parameters.json'
 if not parameter_file.is_file():raise SystemExit('Missing runtime parameters; result retained, validation incomplete: '+a.id)
 params=json.loads(parameter_file.read_text())
 mp=params['mppi_racer'];pf=params['particle_filter']
 assert (mp['samples'],mp['horizon'],mp['gap_close'],mp['bounds_margin'],mp['seed'])==(1024,30,.05,.08,a.seed)
 assert (pf['max_particles'],pf['range_method'],pf['motion_dispersion_x'],pf['motion_dispersion_y'],pf['motion_dispersion_theta'])==(1000,'rm',.02,.01,.1)
 assert params['speed_scaler']['global_limit']==.7
 expected='/b_noise/imu' if a.relay else '/vesc/sensors/imu/raw'
 assert params['ekf_filter_node']['imu0']==expected
 print(json.dumps({'result':summary['reason'],'laps':summary['laps_completed'],'collisions':summary['collisions'],'parameters_verified':True}))
 if summary['reason']!='laps_done' or summary['laps_completed']!=3 or summary['collisions']['total']!=0:raise SystemExit(2)
if __name__=='__main__':main()
