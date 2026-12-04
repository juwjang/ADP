import os,signal,subprocess
from pathlib import Path
out=Path('/evidence/environment');env=dict(os.environ,ROS_DOMAIN_ID='74',ROS_LOCALHOST_ONLY='1')
binary='/tmp/noise_ws/install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp'
with (out/'noinput-node.log').open('w') as log:
 p=subprocess.Popen([binary,'--ros-args','-r','__node:=mppi_racer','--params-file','/evidence/smoke-base-r1/extra_params.yaml'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
 try:
  r=subprocess.run(['python3','/tools/snapshot_parameters.py','mppi_racer'],env=env,text=True,capture_output=True,timeout=15)
  (out/'mppi-noinput-parameters.json').write_text(r.stdout);(out/'mppi-noinput-parameters.stderr').write_text(r.stderr)
  assert r.returncode==0,r.stderr
 finally:
  if p.poll() is None:os.killpg(p.pid,signal.SIGINT);p.wait(timeout=10)
print(r.stdout)
