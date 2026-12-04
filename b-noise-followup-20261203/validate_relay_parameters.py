"""Verify startup rejection of invalid ROS parameters and resolved topic loops."""
import json,os,subprocess
cases=[['gaussian_std:=-0.1'],['noise_seed:=-1'],['input_topic:=/same','output_topic:=/same']]
results=[]
for fields in cases:
 cmd=['python3','/tools/noise_relay.py','--ros-args']
 for field in fields:cmd+=['-p',field]
 p=subprocess.run(cmd,env=dict(os.environ,ROS_DOMAIN_ID='73',ROS_LOCALHOST_ONLY='1'),capture_output=True,text=True,timeout=10)
 assert p.returncode!=0 and 'ValueError' in p.stderr,(fields,p.returncode,p.stderr)
 results.append(dict(parameters=fields,rejected=True,returncode=p.returncode))
print(json.dumps(results,indent=2))
