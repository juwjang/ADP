"""Serial execution of a frozen development matrix; refuses a failed baseline gate."""
import argparse,hashlib,json,subprocess
from pathlib import Path
from analyze import analyze
root=Path(__file__).resolve().parent
p=argparse.ArgumentParser();p.add_argument('--evidence-root',default='/evidence/matrix');a=p.parse_args()
raw=(root/'trial_manifest.json').read_bytes();manifest=json.loads(raw);gate=json.loads((root/'gate.json').read_text())
if gate['manifest_sha256']!=hashlib.sha256(raw).hexdigest():raise SystemExit('manifest changed after gate')
if not all(gate[k] for k in ['baseline_smoke_passed','zero_relay_smoke_passed','sensor_audit_passed','relay_tests_passed']):raise SystemExit('baseline/sensor/relay gate not passed; see NOISE_TEST_REPORT.md')
if not gate.get('duplicate_matrix_authorized',False):raise SystemExit('duplicate matrix not authorized; confirm scope with team lead')
out=Path(a.evidence_root);out.mkdir(parents=True,exist_ok=True);results=[]
for trial in manifest['trials']:
 path=out/trial['id']
 if path.exists():raise SystemExit('Existing run: resume only with a reviewed manifest of remaining IDs')
 command=['bash','/tools/run_in_env.sh','--out',str(path),'--obstacle-seed',str(trial['obstacle_seed']),'--mppi-seed',str(trial['mppi_seed']),'--noise-seed',str(trial['noise_seed']),'--sigma',str(trial['sigma']),'--bias',str(trial['bias']),'--laps',str(trial['laps']),'--obstacles',str(trial['requested_obstacles']),'--relay']
 completed=subprocess.run(command);result=analyze(path);result['id']=trial['id'];result['runner_returncode']=completed.returncode;results.append(result)
 (out/'summary.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')
 if result['reason'] in ['setup_error','setup_failed'] or completed.returncode:raise SystemExit('Environment failure retained; review before remaining trials')
