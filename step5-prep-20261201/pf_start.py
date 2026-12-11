"""Use EV2's pre-start PF check in a domain without a controller. Never import its executable main."""
import ast
import subprocess
import sys
from pathlib import Path

repo=Path(__file__).resolve().parents[1]
module=ast.parse((repo/"sim_kit/EV2_sim_eval.py").read_text())
assignment=next(n for n in module.body if isinstance(n,ast.Assign) and getattr(n.targets[0],"id","")=="INIT_PF")
x,y,yaw,logpath=sys.argv[1:]
subprocess.run([sys.executable,"-c",ast.literal_eval(assignment.value),x,y,yaw,
                "0.1","0.05","4","1.0","2.0",logpath],check=True,timeout=75)
