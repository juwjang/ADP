"""Build-local oracles for private Phase 1 functions; never calls MPPI.step."""
import json
import sys
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

import numpy as np

from costs_reference import vector_input
from mppi_racer import costs
from mppi_racer.mppi import MPPI, MPPIParams
from mppi_racer.track import Track
from mppi_racer.group_plan import dref_profile


def encode(x):
    if isinstance(x, np.ndarray):
        return encode(x.tolist())
    if isinstance(x, dict):
        return {k: encode(v) for k,v in x.items()}
    if isinstance(x, (tuple,list)):
        return [encode(v) for v in x]
    if isinstance(x, float) and not np.isfinite(x):
        return str(x)
    return x


def stage_oracle(m, traj, steer, idx, obs):
    terms = {}
    mask = None
    def capture(name, fn):
        def call(*args, **kwargs):
            nonlocal mask
            value = fn(*args, **kwargs)
            if name == "side_pref_cost":
                terms["side_raw"], mask = value
            else:
                terms[name] = value.copy()
            return value
        return call
    with ExitStack() as stack:
        for name in ("tracking_cost","speed_cost","lateral_accel_cost","bounds_cost",
                     "wall_hit_cost","obstacle_cost","ttc_cost","side_pref_cost"):
            stack.enter_context(patch.object(costs,name,capture(name,getattr(costs,name))))
        cost, ttc = m._stage_costs(traj, steer, idx, obs)
    if m.params.w_terminal > 0:
        term = np.zeros_like(cost)
        term[:,-1] = m.params.w_terminal * terms["tracking_cost"][:,-1]
        terms["terminal"] = term
    if mask is not None:
        _, _, d = m._frenet(traj,idx)
        terms["side_net"] = terms["side_raw"] - min(m.params.side_pref_w,m.params.w_d)*d**2*mask
    return dict(terms=terms, mask=mask, cost=cost, ttc=ttc)


def reference():
    th=np.linspace(0,2*np.pi,400,endpoint=False)
    x,y=10*np.cos(th),10*np.sin(th)
    vx=np.full(400,8.)
    vx[100:140]=2.
    tr=Track(x,y,vx,np.full(400,1.5),np.full(400,1.5))
    options=dict(samples=2,horizon=20,w_terminal=4.,wall_hit_w=8.,w_speed_under=3.,
                 vref_gain=1.2,side_pref_w=30.,side_pref_clip=1,profile_a_lat=100.,
                 yaw_understeer=.08,obs_yaw_understeer=.04)
    p=MPPIParams(**options)
    m=MPPI(tr,p,seed=123)
    state=[9.,0.,np.pi/2,4.]
    idx=tr.locate(*state[:2])
    controls=np.random.default_rng(18).normal(size=(2,p.horizon,2))*[.2,2.]
    controls[1,:,0]=-.4
    obs=np.array([[1.,1.4,-.4,-.1,0.,0.],[3.,3.3,.2,.55,1.,-.1]])
    group=dict(car_s=-.25,knots_s=np.array([0.,1.,4.]),knots_d=np.array([0.,.55,-.25]))
    fn=lambda s: dref_profile(group["knots_s"],group["knots_d"],s)
    pp_queries=[]
    def pp_ref(s):
        pp_queries.append(s)
        return fn(s)
    result=dict(x=x,y=y,vx=vx,options=options,state=state,idx=idx,controls=controls,obs=obs,
                pp=m.pp_steering_plan(state,.25,idx), left=m.pp_steering_plan(state,.25,idx,.6),
                right=m.pp_steering_plan(state,.25,idx,-.6),
                group_pp=m.pp_steering_plan(state,.25,idx,-.6,pp_ref), pp_queries=pp_queries,
                pp_values=fn(np.array(pp_queries)),
                speed=[m.speed_profile(i) for i in (0,int(.95*tr.n*.25),tr.n//2+20,-1)])
    # Capture normal draws before channel scaling. Knot replay tests the interpolation
    # independently of the production engine's normal distribution.
    result["knots"]=np.random.default_rng(123).normal(size=(2,p.noise_knots,2))
    result["noise"]=m._sample_noise(.7,.23,1.8)
    result["models"]=[]
    for sub,mode in ((0,False),(2,False),(2,True)):
        p.model_st_substeps=sub
        m._obs_mode=mode
        result["models"].append(m._rollout(state,.25,controls))
    traj,steer=result["models"][0]
    result["frenet"]=m._frenet(traj,idx)
    stages={}
    for name, obstacles in (("empty",obs[:0]),("single",obs[:1]),("multi",obs),("group",obs),("memory",obs[:0])):
        m._grp=group if name=="group" else None
        if name=="memory":
            p.side_keep=1
            m._idx=idx
            m._clock=lambda: 0.
            m._update_side_memory(obs)
        stages[name]=stage_oracle(m,traj,steer,idx,obstacles)
    result.update(stages=stages, group_s=tr.s_diff(result["frenet"][1],group["car_s"]))
    result["group_d"]=fn(result["group_s"])
    # Replay input order, association, hysteresis, TTL and passing on one instance.
    mem=MPPI(tr,MPPIParams(side_keep_ttl=1.,side_hyst=.5))
    events=[]
    def box(s,d):
        return [s,s,d,d,0.,0.]
    for now, hint, boxes in [
            (0.,0,[box(1.,0.),box(1.2,.4)]),
            (.25,0,[box(1.2,.25),box(1.,-.1)]),
            (.5,0,[box(1.,.26),box(1.2,-.1)]),
            (1.5,0,[]),(np.nextafter(1.5,2.),0,[]),
            (2.,0,[box(tr.length-.1,-.2)]),(2.1,0,[box(.1,.1)]),
            (2.15,30,[])]:
        mem._idx=hint
        mem._clock=lambda: now
        mem._update_side_memory(np.array(boxes).reshape(-1,6))
        events.append(dict(now=now,idx=hint,obs=boxes,expected=mem._side_mem))
    result["memory_events"]=events
    result["handover"]={name: vector_input(name) for name in ("clear","obstacle")}
    return result


if __name__=="__main__":
    Path(sys.argv[1]).write_text(json.dumps(encode(reference()),allow_nan=False,separators=(",",":")))
    # Test-only loader for both complete JSON parameter sets and partial overrides.
    fields = [f'if (j.contains("{k}")) p.{k}=j.at("{k}");' for k in MPPIParams.__annotations__]
    Path(sys.argv[2]).write_text("\n".join(fields)+"\n")
