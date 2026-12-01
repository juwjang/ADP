"""Extend only the smoke client's parameter query, using the installed pinned ROS node."""
import os
from pathlib import Path

out = Path(os.environ["OUT"])/"ros"
for mode in ("off","y"):
    work = out/("params-"+mode)
    (work/"test").mkdir(parents=True)
    (work/"config").symlink_to((out/mode/"config").resolve())
    old = (out/mode/"test/smoke.py").read_text()
    key = "  req=GetParameters.Request();req.names=names"
    new = """  names += ['grp_plan','grp_clearance','grp_cl_w','grp_c_min','bounds_margin','grp_clip','grp_clip_margin']
  expected += [0,0,1000.,.10,.10,0,.10] if mode=='off' else [1,1,50.,.05,.08,0,.10]
  req=GetParameters.Request();req.names=names"""
    assert old.count(key)==1
    (work/"test/smoke.py").write_text(old.replace(key,new).replace(str(out/mode)+"/",str(work)+"/"))
