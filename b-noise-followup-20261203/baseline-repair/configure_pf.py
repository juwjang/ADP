"""Only use inside the dedicated reproduction container; no course source bundled."""
import argparse, hashlib, json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('mode',choices=['apply','restore']);a=p.parse_args()
root=Path('/home/misys/forza_ws/race_stack')
original='015f65a64ba58496331f4747b22b114c758db3b8c4e106283bcc3d031713f29e'
success='caa6f45a4a63c59bd59f3b85227750c5b07410288393d2ed2e525bd8e36a7c6d'
paths=[root/'particle_filter/config/localize.yaml',root/'install/particle_filter/share/particle_filter/config/localize.yaml']
changes=[]
for path in paths:
 text=path.read_text();sha=hashlib.sha256(text.encode()).hexdigest()
 if sha not in [original,success]:raise SystemExit('Unexpected PF config fingerprint: '+str(path))
 target=text.replace('max_particles: 3000','max_particles: 1000') if a.mode=='apply' else text.replace('max_particles: 1000','max_particles: 3000')
 expected=success if a.mode=='apply' else original
 assert hashlib.sha256(target.encode()).hexdigest()==expected
 changes.append((path,target))
for path,text in changes:path.write_text(text)
if a.mode=='restore':
 source=Path('/kit/jang_work_20261201/gt_removal_patches/state_estimation/config/ekf_gt_free.yaml')
 data=source.read_bytes();assert hashlib.sha256(data).hexdigest()=='7010f24fab9b4c68e9219429830a954d71f8de4318ffef6a54186d8eac8a85ef'
 (root/'install/state_estimation/share/state_estimation/config/ekf_gt_free.yaml').write_bytes(data)
print(json.dumps({'mode':a.mode,'pf_sha256':expected,'note':'PF setting only; diagnostic counter binary remains. Restore EKF original topic when mode=restore.'}))
