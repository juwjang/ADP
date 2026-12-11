"""Build-local Phase 1 cost oracles, including empty shapes and boolean masks."""
import argparse
import functools
import inspect
import json
from pathlib import Path
import runpy
import sys

import numpy as np

base = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(base / "python_reference"))
from mppi_racer import costs
from mppi_racer.group_plan import GroupPlanner, dref_profile
from mppi_racer.model import rollout_st
from mppi_racer.mppi import MPPI, MPPIParams
from mppi_racer.track import Track

DEFERRED = {
    "test_option_off_and_no_obstacles_is_identical_to_baseline",
    "test_option_off_with_obstacle_is_identical_to_baseline",
    "test_option_on_changes_cost_when_obstacle_is_near",
    "test_side_keep_off_is_identical_to_step1",
    "test_side_keep_remembers_side_after_obstacle_disappears_then_expires",
    "test_side_keep_hysteresis_keeps_side_unless_other_side_much_wider",
    "test_side_pref_clip_off_is_identical_and_on_changes_cost_in_narrow_bounds",
}


def pack(x):
    if x is None:
        return None
    if isinstance(x, Track):
        return dict(n=x.n, spacing=x.spacing, left=x.d_left.tolist(), right=x.d_right.tolist())
    a = np.asarray(x)
    return dict(shape=a.shape, values=[v if np.isfinite(v) else str(v) for v in a.ravel().tolist()])


def vector_input(name):
    path = base.parent / "docs/handover/vectors" / (name + ".json")
    data = json.loads(path.read_text())
    spec = data["track_input"]
    theta = np.linspace(0, 2*np.pi, spec["theta_count"], endpoint=False)
    x, y = spec["radius"]*np.cos(theta), spec["radius"]*np.sin(theta)
    tr = Track(x, y, np.full(x.size, spec["speed"]), np.full(x.size, spec["boundary"]),
               np.full(x.size, spec["boundary"]))
    p = MPPIParams(**data["params"])
    state = np.array(data["input"]["state"])
    obs = np.array(data["input"]["obstacles"]).reshape(-1, 6)
    idx, car_s, car_d = tr.project(state[:1], state[1:2], np.array([tr.locate(*state[:2])]))
    ref = np.zeros((p.samples, p.horizon))
    if len(obs) and p.grp_plan:
        planner = GroupPlanner(tr, p.half_width, p.grp_range, p.grp_gap, p.grp_c_pref, p.grp_c_min,
                               p.grp_kappa_max, p.grp_shift_ay, p.grp_release, clip=p.grp_clip,
                               clip_margin=p.grp_clip_margin, switch=p.grp_switch,
                               switch_margin=p.grp_switch_margin, switch_lock=p.grp_switch_lock,
                               clearance=p.grp_clearance, cl_thr=p.grp_cl_thr, cl_w=p.grp_cl_w)
        plan = planner.plan(car_s[0], car_d[0], state[3], obs)
        if plan is not None:
            traj, _ = rollout_st(state, data["input"]["steer_now"], np.asarray(data["candidates"]),
                                 p.dt, p.v_max, p.steer_max, p.steer_rate_max, p.model_st_substeps)
            _, s, _ = MPPI(tr, p)._frenet(traj, idx[0])
            ref = dref_profile(plan["knots_s"], plan["knots_d"], tr.s_diff(s, car_s[0]))
    return dict(x=x.tolist(), y=y.tolist(), dref=ref.tolist())


def generate():
    cases = {}
    active = []
    def record(fn):
        signature = inspect.signature(fn)
        @functools.wraps(fn)
        def call(*args, **kwargs):
            bound = signature.bind(*args, **kwargs)
            bound.apply_defaults()
            result = fn(*args, **kwargs)
            outputs = result if isinstance(result, tuple) else (result,)
            active.append(dict(fn=fn.__name__, args={k: pack(v) for k,v in bound.arguments.items()},
                               outputs=[pack(v) for v in outputs]))
            return result
        return call

    for name, fn in inspect.getmembers(costs, inspect.isfunction):
        setattr(costs, name, record(fn))
    for file in ("costs", "ttc_overlap", "wall_hit", "side_pref", "shield_fix"):
        suite = runpy.run_path(str(base / "python_reference/test" / ("test_"+file+".py")))
        for name, test in suite.items():
            if name.startswith("test_") and name not in DEFERRED:
                active = cases[name[5:]] = []
                test()
    active = cases["edge_contracts"] = []
    n = 400
    theta = np.linspace(0, 2*np.pi, n, endpoint=False)
    x, y = 10*np.cos(theta), 10*np.sin(theta)
    tr = Track(x, y, np.ones(n), np.ones(n), np.ones(n))
    tr.d_left[:5] = [1, 2, 3, 4, 5]
    idx = np.array([.5, 1.5, 2.5, -.5])*tr.spacing
    obs = np.zeros((4,6))
    obs[:,0] = obs[:,1] = idx
    costs.side_room(obs,tr,.1)
    costs.side_targets(obs,tr,.15,.3,.2,.1)
    costs.side_targets(obs,tr,.15,.3,.2,.1,sign=[-1,1,0,-1])
    costs.side_targets(obs,tr,.15,.3,.2,.1,sign=np.array([[-1.],[1.]]))
    costs.obstacle_cost(-.1,-.2,-.3,.2,.1,2.,1.)
    edge = .875
    wall = np.array([np.nextafter(edge,0.),edge,np.nextafter(edge,1.)])
    for sign in (1,-1):
        costs.wall_hit_cost(sign*wall,1.,1.,.125,.25,800.)
    a=np.array([[[-.1,0.,.2],[.3,.3,np.inf]]])
    b=np.full(a.shape,-.2)
    d=np.array([[[0.,-.1,-.2],[-.01,-.1,np.nan]]])
    for m in (0,1,3):
        costs.obstacle_gaps(np.zeros((1,1)),np.zeros((1,1)),np.zeros((1,1)),obs[:m],tr,.15,.25)
        costs.obstacle_cost(a[...,:m],b[...,:m],d[...,:m],.3,.25,3.,5.)
        costs.time_to_collision(a[...,:m],d[...,:m],np.ones((1,2)),np.zeros(m),b[...,:m])
    costs.time_to_collision(np.ones((3,1)), -np.ones((3,1)),
                            np.array([np.nextafter(.001,0),.001,np.nextafter(.001,1)]), np.zeros(1))
    costs.side_pref_cost(a,b,np.array([[.1,0.]]),np.array([.8,-.3,.5]),.5,2.)
    costs.side_pref_cost(np.array([[-np.inf,np.nan]]),np.array([[-1.,-1.]]),np.nan,np.ones(2),2.,0.)
    costs.ttc_cost(np.array([-np.inf,np.inf,np.nan]),1.5,0.)
    costs.tracking_cost(np.array([[1.],[2.]]),np.array([0.,.5,1.]),0.,0.)
    costs.obstacle_cost(a,b,d,.3,.25,0.,0.)
    costs.speed_cost(np.nan,1.,np.inf,0.,1.,0.)
    costs.bounds_cost(np.array([0.,np.nan]),np.inf,1.,.1,.1,0.)
    costs.lateral_accel_cost(np.inf,0.,.33,1.,0.)
    costs.wall_hit_cost(np.inf,1.,1.,.1,.1,0.)
    costs.shield_speed(np.nan,.2,.5,1.)
    costs.shield_command(0.,np.nan,1.,1)
    # Joint boundary grid. Treat each obstacle as a one-element row so the masks
    # can be checked separately even when several different sums would coincide.
    axes = [[-.25, 0., np.nextafter(0., 1.), .25], [-.25, 0., .25],
            [-.25, 0., .25], [0., .001, np.nextafter(.001, 1.)]]
    ahead, behind, gap, closing = [a.ravel() for a in np.meshgrid(*axes, indexing="ij")]
    mask_cases = dict(ahead=pack(ahead[:, None]), behind=pack(behind[:, None]),
                      gap=pack(gap[:, None]), closing=pack(closing),
                      collision=((np.maximum(ahead, behind)<0) & (gap<0)).tolist(),
                      near_positive=((np.maximum(ahead, behind)<.25) & (gap<.25)).tolist(),
                      approaching=((ahead>0) & (gap<0) & (closing>.001)).tolist(),
                      overlap=((ahead<=0) & (behind<=0) & (gap<0)).tolist())
    return dict(cases=cases, circle_x=x.tolist(), circle_y=y.tolist(), mask_cases=mask_cases)


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("output",type=Path)
    path=parser.parse_args().output
    extra={name: vector_input(name) for name in ("clear","obstacle")}
    with np.errstate(invalid="ignore"):
        data=generate()
    data["vector_input"]=extra
    path.write_text(json.dumps(data,allow_nan=False,separators=(",",":")))
