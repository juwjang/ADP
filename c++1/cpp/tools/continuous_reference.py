"""Build-only Python oracle for Phase 1 run_continuous. Never writes handover vectors."""
import json
import sys
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python_reference"))
from mppi_racer import costs, group_plan, mppi
from mppi_racer.track import Track


class Arrays:
    """Shape and element offset in a native float64 companion file (same build host)."""
    def __init__(self, stream):
        self.stream = stream

    def put(self, value):
        a = np.asarray(value, dtype=np.float64)
        offset = self.stream.tell() // a.itemsize
        a.tofile(self.stream)
        return {"shape": a.shape, "offset": offset}


def record(controller, row, noise, arrays, now, shift):
    p = controller.params
    state = np.array(row["state"])
    obs = np.array(row["obstacles"]).reshape(-1, 6)
    out = dict(time=now, shift=shift, steer_now=0., queries=[], parts={})
    # Save views immediately: Python adds stage costs in place.
    rollout = controller._rollout
    stage, frenet = controller._stage_costs, controller._frenet
    interpolate = group_plan.dref_profile
    old_planner = controller._grp_planner
    out["clear"] = bool(p.grp_plan and not len(obs) and old_planner is not None)
    out["idx_before"] = controller._idx
    calls = 0

    def draw(*args, **kwargs):
        nonlocal calls
        calls += 1
        return noise

    def plan(planner, s, d, v, obstacles):
        out["arguments"] = [float(s), float(d), float(v)]
        out["obstacles"] = obstacles.tolist()
        g = row["group"]
        if g is None:
            return None
        # B's saved knots are the boundary input. MPPI fills car_s itself.
        return dict(knots_s=np.array(g["knots_s"]), knots_d=np.array(g["knots_d"]),
                    sides=g["sides"], cost=g["cost"], n=g["n"])

    def dref(ks, kd, s):
        d = interpolate(ks, kd, s)
        out["queries"].append([arrays.put(s), arrays.put(d)])
        return d

    def record_rollout(state, steer, controls):
        if len(controls) == p.samples:
            out["candidates"] = arrays.put(controls)
        return rollout(state, steer, controls)

    def record_frenet(traj, idx):
        result = frenet(traj, idx)
        if len(traj) == p.samples:
            out["indices"] = arrays.put(result[0])
        return result

    def record_stage(traj, *args):
        if len(traj) != p.samples:
            return stage(traj, *args)
        names = ("tracking_cost", "speed_cost", "lateral_accel_cost", "bounds_cost",
                 "wall_hit_cost", "obstacle_cost", "ttc_cost")
        with ExitStack() as stack:
            for name in names:
                def cost(*a, fn=getattr(costs, name), key=name, **kw):
                    term = fn(*a, **kw)
                    out["parts"][key] = arrays.put(term)
                    return term
                stack.enter_context(patch.object(costs, name, cost))
            per_step, ttc = stage(traj, *args)
        out["stage"] = arrays.put(per_step)
        out["ttc"] = arrays.put(ttc)
        captured["stage"] = per_step
        return per_step, ttc

    captured = {}
    original_smooth = costs.smoothness_cost
    def smooth(*args):
        values = original_smooth(*args)
        out["smooth"] = arrays.put(values)
        out["totals"] = arrays.put(captured["stage"].sum(axis=1) + values)
        return values

    dot = np.tensordot
    def record_mean(weights, controls, axes):
        out["weights"] = arrays.put(weights)
        return dot(weights, controls, axes=axes)

    with ExitStack() as stack:
        for owner, key, fn in ((controller, "_sample_noise", draw), (controller, "_clock", lambda: now),
                               (controller, "_rollout", record_rollout), (controller, "_frenet", record_frenet),
                               (controller, "_stage_costs", record_stage), (costs, "smoothness_cost", smooth),
                               (np, "tensordot", record_mean), (group_plan.GroupPlanner, "plan", plan),
                               (group_plan, "dref_profile", dref)):
            stack.enter_context(patch.object(owner, key, fn))
        result = controller.step(state, obs, shift=shift, steer_now=0.)
    assert calls == 1
    out["steer_plan"] = arrays.put(result.steer_plan)
    out["speed"] = result.speed
    out["obs_mode"] = controller._obs_mode
    out["side_memory"] = [dict(obs=m["obs"].tolist(), sign=m["sign"], time=m["t"])
                          for m in controller._side_mem]
    return out


def transition_case(track):
    """An independent side_keep-on scenario; never append callbacks to the archived vector."""
    p = mppi.MPPIParams(samples=2, horizon=3, grp_plan=1, side_keep=1, side_pref_w=20.,
                        side_keep_ttl=.05, obs_fallback=1)
    ctrl = mppi.MPPI(track, p, seed=2026)
    ctrl._sample_noise = lambda *args, **kwargs: np.zeros((p.samples, p.horizon, 2))
    state = [track.x[0], track.y[0], track.psi[0], 2.]
    near = [0., .3, -.2, .2, 0., 0.]
    far = [3., 3.3, .4, .6, 0., 0.]
    rows = []
    # First two observations reverse input order; the last three are absent.
    for now, obs in [(0., [near, far]), (.025, [far, near]), (.05, []),
                     (.025 + p.side_keep_ttl, []), (.1, [])]:
        ctrl._clock = lambda: now
        clear = not obs and ctrl._grp_planner is not None
        with patch.object(group_plan.GroupPlanner, "plan", return_value=None) as spy:
            r = ctrl.step(state, obs, shift=False, steer_now=0.)
        rows.append(dict(time=now, obstacles=obs, calls=spy.call_count, clear=clear,
                         side=[[*m["obs"], m["sign"], m["t"]] for m in ctrl._side_mem],
                         obs_mode=ctrl._obs_mode, shield=r.shield))
    return dict(params=vars(p), state=state, steps=rows)


def generate(vector, output):
    data = json.loads(vector.read_text())
    params = mppi.MPPIParams(**data["params"])
    assert (params.samples, params.horizon, params.dt) == (1024, 30, .05)
    assert len(data["rng_normal"]) == 64 and len(data["steps"]) == len(data["noise"]) == 30
    # run_continuous uses the NumPy path, including when Numba is present locally.
    assert data["numba_fast"] is False
    theta = np.linspace(0, 2 * np.pi, 120, endpoint=False)
    x, y = 10 * np.cos(theta), 10 * np.sin(theta)
    speed, wall = np.full(120, 4.), np.full(120, 2.)
    track = Track(x, y, speed, wall, wall)
    ctrl = mppi.MPPI(track, params, seed=2026)
    meta = dict(x=x.tolist(), y=y.tolist(), speed=speed.tolist(), wall=wall.tolist(), steps=[])
    with output.with_suffix(".bin").open("wb") as stream, patch.object(mppi, "rollout_st_fast", None):
        meta["transition"] = transition_case(track)
        arrays = Arrays(stream)
        for i, row in enumerate(data["steps"]):
            noise = np.asarray(data["noise"][i])
            assert noise.shape == (params.samples, params.horizon, 2)
            meta["steps"].append(record(ctrl, row, noise, arrays, i * .025, i > 0 and i % 2 == 0))
    output.write_text(json.dumps(meta, allow_nan=False))


if __name__ == "__main__":
    generate(Path(sys.argv[1]), Path(sys.argv[2]))
