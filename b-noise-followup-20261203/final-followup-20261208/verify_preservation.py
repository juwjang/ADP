"""Read-only preservation audit; run after restoring the owned test runtime."""
import hashlib,json,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent
repo=HERE.parent.parent
m=json.loads((HERE.parent/'baseline-repair/environment_manifest.json').read_text())
old=Path('/home/user/adp-local-baseline-repair')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
counts={}
for key in ('private_inputs_sha256','evidence_sha256'):
 for rel,expected in m[key].items():assert sha(old/rel)==expected,rel
 counts[key]=len(m[key])
old_zero=Path('/home/user/adp-zero-relay-20261207/experiments')
zero_hashes={}
for row in json.loads((HERE.parent/'zero-relay-20261207/new_audit.json').read_text()):zero_hashes.update(row['sha256'])
for rel,expected in zero_hashes.items():assert sha(old_zero/rel)==expected,rel
counts['previous_zero_raw_files']=len(zero_hashes)
gate=HERE.parent/'gate.json'
assert gate.read_bytes()==subprocess.check_output(['git','show','64ae6e3a3e9bc640ce60362e11653db524f97ed8:b-noise-followup-20261203/gate.json'],cwd=repo)
name='adp-final-followup-20261208'
state=json.loads(subprocess.check_output(['docker','inspect',name]))[0]
assert state['Config']['Labels'].get('adp.final.owner')=='20261208'
expected=dict(m['protected_files']['original'])
expected.update({'/'+k:v['successful_sha256'] for k,v in m['runtime_comparison'].items()})
code='import hashlib,json; from pathlib import Path; expected='+repr(expected)+'; actual={p:hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in expected}; assert actual==expected; print(json.dumps(actual))'
actual=json.loads(subprocess.check_output(['docker','exec',name,'python3','-c',code]))
service=subprocess.check_output(['systemctl','show','systemd-timesyncd','-p','ActiveState','-p','UnitFileState'],text=True)
assert 'ActiveState=active' in service and 'UnitFileState=enabled' in service
out={'preserved_old_files':counts,'gate_sha256':sha(gate),'gate_unchanged':True,'runtime_restored':True,'runtime_checked_files':len(actual),'runtime_sha256':actual,'time_service':service.strip(),'image':state['Image']}
(HERE/'preservation.json').write_text(json.dumps(out,indent=2)+'\n')
print(json.dumps({k:v for k,v in out.items() if k!='runtime_sha256'}))
