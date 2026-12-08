"""Execute the frozen six-trial validation serially; preserve every attempt."""
import json,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
root=Path('/home/user/adp-final-followup-20261208');manifest=HERE/'validation_manifest.json';trials=json.loads(manifest.read_text())['trials'];results=[]
for trial in trials:
 n=trial['id'];log=root/(n+'-runner.log')
 if log.exists():raise SystemExit('Existing attempt log; explicit reviewed resume required: '+n)
 print('START '+n,flush=True)
 with log.open('w') as f:
  completed=subprocess.run([sys.executable,str(HERE/'run_one.py'),n,'--manifest',str(manifest)],stdout=f,stderr=subprocess.STDOUT)
 summary=root/'experiments'/(n+'-summary.json')
 if not summary.exists():
  results.append({'id':n,'returncode':completed.returncode,'reason':'runner_failed_no_summary'});(root/'validation-batch.json').write_text(json.dumps(results,indent=2));raise SystemExit('No summary; preserved log '+str(log))
 s=json.loads(summary.read_text());row={k:s.get(k) for k in ('id','reason','laps_completed','collisions')};row['runner_returncode']=completed.returncode;row['pf_seed']=trial['pf_seed'];row['mppi_seed']=trial['mppi_seed'];results.append(row)
 (root/'validation-batch.json').write_text(json.dumps(results,indent=2)+'\n');print(json.dumps(row),flush=True)
 if s['reason'] not in ('laps_done','collision'):raise SystemExit('Environment/nonstandard result retained; remaining trials not run')
print('FROZEN_BATCH_FINISHED',flush=True)