"""Build-local B-boundary replay and deterministic reference noise for plant tests."""
import json
import runpy
import sys
from pathlib import Path
from unittest.mock import patch

import numpy as np
from costs_reference import base
from mppi_racer import group_plan
from mppi_racer.mppi import MPPI, MPPIParams
from mppi_racer.track import Track

out=Path(sys.argv[1])
cases={}
for name in ("clear","obstacle"):
    data=json.loads((base.parent/"docs/handover/vectors"/(name+".json")).read_text())
    spec=data["track_input"]
    theta=np.linspace(0,2*np.pi,spec["theta_count"],endpoint=False)
    x,y=spec["radius"]*np.cos(theta),spec["radius"]*np.sin(theta)
    tr=Track(x,y,np.full(x.size,spec["speed"]),np.full(x.size,spec["boundary"]),np.full(x.size,spec["boundary"]))
    p=MPPIParams(**data["params"])
    m=MPPI(tr,p)
    inputs=data["input"]
    m.u=np.array(inputs["previous_u"])
    m.prev_u=np.array(inputs["previous_control"])
    m._sample_noise=lambda *args,**kwargs:np.array(data["noise"])
    queries=[]
    original=group_plan.dref_profile
    def capture(ks,kd,s):
        result=original(ks,kd,s)
        queries.append(dict(s=np.asarray(s).tolist(),d=np.asarray(result).tolist()))
        return result
    plan_input = {}
    original_plan=group_plan.GroupPlanner.plan
    def record_plan(planner, s, d, v, obs):
        plan_input.update(s=s, d=d, v=v, obstacles=obs.tolist())
        # B's own interpolation calls are internal to plan(), outside A's boundary.
        with patch.object(group_plan,"dref_profile",original):
            return original_plan(planner, s, d, v, obs)
    with patch.object(group_plan.GroupPlanner,"plan",record_plan), patch.object(group_plan,"dref_profile",capture):
        result=m.step(inputs["state"],inputs["obstacles"],shift=inputs["shift"],steer_now=inputs["steer_now"])
    cases[name]=dict(x=x.tolist(),y=y.tolist(),plan=m._grp,plan_input=plan_input,queries=queries,idx=m._idx,steer_plan=result.steer_plan)
# Reuse exactly the original seam test's random draws on each rotated grid.
p=MPPIParams(horizon=20,samples=128,pp_fraction=.25,speed_profile_mode=2)
cases["seam_noise"]=MPPI(tr,p,seed=7)._sample_noise()
make_ellipse = runpy.run_path(str(base / "python_reference/test/test_mppi.py"))["_ellipse_track"]
seam = make_ellipse(0)
cases["seam_outputs"] = {}
for pos in (3, 120, 350):
    state = [seam.x[pos], seam.y[pos], seam.psi[pos] + 0.05, 3.0]
    for shift in (0, 50, 200, 300):
        planner = MPPI(make_ellipse(shift), p, seed=7)
        command = planner.step(state, [], steer_now=0.0)
        cases["seam_outputs"][f"{pos}/{shift}"] = [
            command.steer, command.accel, planner.speed_profile(planner._idx), command.cost
        ]
# Exercise the NumPy exp/min/divide path with finite underflow, +inf and NaN.
p=MPPIParams(samples=2,horizon=1,lam=1e-300)
small=MPPI(tr,p)
fixed=np.zeros((2,1,2))
fixed[1,0,1]=5.
small._sample_noise=lambda *args,**kwargs:fixed.copy()
cases["extreme"]=[]
with np.errstate(all="ignore"):
    for w in (p.w_speed,np.inf,np.nan):
        p.w_speed=w
        result=small.step([10.,0.,np.pi/2,2.],[])
        cases["extreme"].append([float(v) if np.isfinite(v) else str(v)
                                 for v in (result.cost,result.steer,result.accel)])
out.write_text(json.dumps(cases,default=lambda v:v.tolist(),allow_nan=False))
# Preserve the original test_mppi physical scenarios despite different RNG engines.
for seed,count in enumerate((220,160,160)):
    rng=np.random.default_rng(seed)
    with (out.parent/f"plant_knots_{seed}.bin").open("wb") as stream:
        for _ in range(count):
            rng.normal(size=(1024,6,2)).tofile(stream)
