"""Map actual ROS parameter service replies to the pinned Python declarations."""
import argparse
import ast
import csv
import json
from pathlib import Path


def python_defaults(pkg):
    module = ast.parse((pkg/"mppi.py").read_text())
    params = next(n for n in module.body if isinstance(n,ast.ClassDef) and n.name=="MPPIParams")
    defaults = {n.target.id:ast.literal_eval(n.value) for n in params.body if isinstance(n,ast.AnnAssign)}
    for n in ast.walk(ast.parse((pkg/"node.py").read_text())):
        if isinstance(n,ast.Call) and getattr(n.func,"attr",None)=="declare_parameter" and isinstance(n.args[0],ast.Constant):
            defaults[n.args[0].value]=ast.literal_eval(n.args[1])
    return defaults


def table(root, captures, output):
    labels=("default1","default2","p1_base","p2_off","p2_y")
    observed=[json.loads((captures/(k+".json")).read_text()) for k in labels]
    py=[python_defaults(root/p/"mppi_racer") for p in ("a1/c++1/python_reference","a2/mppi/phase2")]
    names=sorted(set.union(*(set(d) for d in observed+py),{"gpu"}))
    with output.open("x") as f:
        writer=csv.writer(f)
        writer.writerow(["name","cpp_ros_type","python_phase1_default","python_phase2_default",*labels])
        for k in names:
            types={d[k]["type"] for d in observed if k in d}
            assert len(types)<=1,k
            writer.writerow([k,next(iter(types),"-"),*[json.dumps(d[k]) if k in d else "-" for d in py],
                             *[json.dumps(d[k]["value"]) if k in d else "-" for d in observed]])


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    for name in ("worktrees","captures","output"): parser.add_argument(name,type=Path)
    a=parser.parse_args()
    table(a.worktrees,a.captures,a.output)
