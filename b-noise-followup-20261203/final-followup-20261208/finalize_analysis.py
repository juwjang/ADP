"""Analyze completed frozen trials only; never starts or retries a drive."""
import json,subprocess,sys
from pathlib import Path
HERE=Path(__file__).resolve().parent
root=Path('/home/user/adp-final-followup-20261208')
ids=[]
for phase in ('isolation','validation'):
 names=[t['id'] for t in json.loads((HERE/(phase+'_manifest.json')).read_text())['trials'] if (root/'experiments'/(t['id']+'-summary.json')).exists()]
 ids+=names
 if not names:continue
 subprocess.run(['docker','exec','adp-final-followup-20261208','python3','/tools/analyze_initial.py','/evidence','/repair/'+phase+'-initial.json',*names],check=True,stdout=subprocess.DEVNULL)
subprocess.run([sys.executable,str(HERE.parent/'zero-relay-20261207/audit_timing.py'),str(root/'experiments'),str(HERE/'timing_audit.json'),*ids],check=True,stdout=subprocess.DEVNULL)
subprocess.run([sys.executable,str(HERE/'collect_final.py')],check=True)
