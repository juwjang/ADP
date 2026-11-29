#!/usr/bin/env python3
"""CPU MPPI 한 스텝 계측. 원본 파일을 수정하지 않는다."""
import json
import os
import sys
from pathlib import Path

os.environ.setdefault('PYTHONDONTWRITEBYTECODE', '1')
sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tables/archive_1127/pkg_h4_stuck'))
import numpy as np
import scipy
from mppi_racer.track import Track
from mppi_racer.mppi import MPPI, MPPIParams
from mppi_racer import costs
from mppi_racer.command import lowpass, speed_command
from mppi_racer.model import rollout_st_fast


def convert(x):
    if isinstance(x, np.ndarray):
        return convert(x.tolist())
    if isinstance(x, (list, tuple)):
        return [convert(v) for v in x]
    if isinstance(x, dict):
        return {k: convert(v) for k, v in x.items()}
    if isinstance(x, (np.bool_, bool)):
        return bool(x)
    if isinstance(x, (np.integer,)):
        return int(x)
    if isinstance(x, (np.floating, float)):
        return float(x) if np.isfinite(x) else ('nan' if np.isnan(x) else ('inf' if x > 0 else '-inf'))
    return x


def run(name, obstacles):
    theta = np.linspace(0, 2*np.pi, 120, endpoint=False)
    tr = Track(10*np.cos(theta), 10*np.sin(theta), np.full(120, 4.), np.full(120, 2.), np.full(120, 2.))
    p = MPPIParams(samples=64, model_st_substeps=2, sigma_steer=.08, sigma_accel=1.,
                   exploration_fraction=.2, pp_fraction=.25, grp_plan=1, grp_clearance=1,
                   grp_switch=1, grp_switch_lock=3., bounds_margin=.25, obs_margin_d=.4,
                   shield_speed=1.5, w_d=30., w_speed=2., a_lat_max=8., sigma_curv_gain=3.)
    m = MPPI(tr, p, seed=2026)
    captured = {}
    sample = m._sample_noise
    def sampling(*a, **kw):
        result = sample(*a, **kw)
        captured['noise'] = result.copy()
        return result
    m._sample_noise = sampling
    rollout = m._rollout
    def record_rollout(state, steer, controls):
        if len(controls) == p.samples:
            captured['candidates'] = controls.copy()
        return rollout(state, steer, controls)
    m._rollout = record_rollout
    stage = m._stage_costs
    def record_stage(*a):
        names = ['tracking_cost', 'speed_cost', 'lateral_accel_cost', 'bounds_cost', 'wall_hit_cost', 'obstacle_cost', 'ttc_cost']
        saved = {n: getattr(costs, n) for n in names}
        parts = {}
        for n in names:
            def wrapper(*args, _n=n, **kwargs):
                val = saved[_n](*args, **kwargs)
                parts[_n] = val.copy()
                return val
            setattr(costs, n, wrapper)
        try:
            result = stage(*a)
        finally:
            for n, fn in saved.items(): setattr(costs, n, fn)
        if len(a[0]) == p.samples:
            captured['stage_costs'] = result[0].copy()
            captured['parts'] = parts
            captured['projection_indices'] = m._frenet(a[0], a[2])[0]
            captured['ttc'] = result[1].copy()
            if len(a[3]):
                idx, s, d = m._frenet(a[0], a[2])
                ahead, behind, gap = costs.obstacle_gaps(s, d, np.broadcast_to(m._times, s.shape), a[3], tr, p.half_width, p.half_length)
                captured['parts']['obstacle_near'] = costs.obstacle_cost(ahead, behind, gap, p.obs_margin_s, p.obs_margin_d, 0., p.w_near, p.obs_inflate)
                captured['parts']['obstacle_collision'] = costs.obstacle_cost(ahead, behind, gap, p.obs_margin_s, p.obs_margin_d, p.w_collision, 0., p.obs_inflate)
        return result
    m._stage_costs = record_stage
    state = np.array([tr.x[0], tr.y[0], tr.psi[0], 2.0], dtype=np.float64)
    obs = np.array(obstacles, dtype=np.float64).reshape(-1, 6)
    res = m.step(state, obs, shift=False, steer_now=0.)
    kloc = float(np.max(np.abs(tr.kappa[(m._idx + np.arange(25)) % tr.n])))
    total = captured['stage_costs'].sum(axis=1) + costs.smoothness_cost(captured['candidates'], np.zeros(2), p.w_dsteer*(1+p.w_dsteer_curv*kloc), p.w_daccel)
    weights = np.exp(-(total-total.min())/p.lam); weights /= weights.sum()
    assert np.allclose(np.tensordot(weights, captured['candidates'], axes=1), m.u, rtol=1e-13, atol=1e-13)
    if res.shield:
        speed = costs.shield_command(state[3], max(float(res.traj[6, 3]), 0.), p.shield_speed, 0)
    else:
        base = speed_command(state[3], res.accel, 2.5, 6., p.v_max)
        speed = min(max(float(res.traj[6, 3]), 0.), p.v_max)
        if state[3] < 1.: speed = max(speed, base)
    data = dict(case=name, source='pkg_h4_stuck CPU', seed=2026, numpy=np.__version__, scipy=scipy.__version__,
                numba_fast=rollout_st_fast is not None, params=vars(p), track_input=dict(theta_count=120, radius=10., speed=4., boundary=2.),
                input=dict(state=state, obstacles=obs, steer_now=0., shift=False, previous_u=np.zeros((p.horizon,2)), previous_control=np.zeros(2)),
                noise=captured['noise'], candidates=captured['candidates'], stage_costs=captured['stage_costs'],
                cost_components=captured['parts'], projection_indices=captured['projection_indices'], ttc=captured['ttc'],
                smoothness=costs.smoothness_cost(captured['candidates'], np.zeros(2), p.w_dsteer*(1+p.w_dsteer_curv*kloc), p.w_daccel),
                total_costs=total, weights=weights, mean_controls=m.u, trajectory=res.traj,
                shield=dict(active=res.shield, min_ttc=res.min_ttc, mppi_speed=res.speed),
                final_command=dict(steer=lowpass(0., res.steer, .5), speed=speed),
                command_conditions='lookahead=6, k_accel=2.5, k_brake=6, alpha=0.5, optional common caps off')
    target = ROOT / 'handover/vectors' / (name + '.json')
    target.write_text(json.dumps(convert(data), ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')
    print(target, 'shield=', res.shield, 'ttc=', res.min_ttc)


def run_continuous():
    from mppi_racer.raw_confirm import RawConfirmer, merge_obstacles
    theta = np.linspace(0, 2*np.pi, 120, endpoint=False)
    tr = Track(10*np.cos(theta), 10*np.sin(theta), np.full(120, 4.), np.full(120, 2.), np.full(120, 2.))
    p = MPPIParams(samples=1024, model_st_substeps=2, sigma_steer=.08, sigma_accel=1., exploration_fraction=.2, pp_fraction=.25, grp_plan=1, grp_clearance=1, grp_switch=1, grp_switch_lock=3., bounds_margin=.25, obs_margin_d=.4, shield_speed=1.5, w_d=30., w_speed=2., a_lat_max=8., sigma_curv_gain=3.)
    m = MPPI(tr, p, seed=2026)
    raw = RawConfirmer(tr, confirm_frames=3, min_size=0.)
    steps = []
    noise_capture = []
    sample = m._sample_noise
    def capture(*a, **kw):
        result = sample(*a, **kw)
        noise_capture.append(result.copy())
        return result
    m._sample_noise = capture
    for i in range(30):
        idx = i % tr.n
        state = np.array([tr.x[idx], tr.y[idx], tr.psi[idx], 2.])
        det = np.array([[3., 3.3, -.2, .2]]) if i < 20 else np.empty((0, 4))
        raw.update(i*.025, det, car_s=idx*tr.spacing)
        obs = merge_obstacles(np.empty((0, 6)), raw.confirmed(), tr)
        prev = m.prev_u.copy()
        out = m.step(state, obs, shift=(i > 0 and i % 2 == 0), steer_now=0.)
        steps.append(convert(dict(state=state, obstacles=obs, raw=raw.cands, prev_u=prev, next_prev_u=m.prev_u.copy(), mean_controls=m.u.copy(), projection_index=m._idx, group=m._grp, group_memory=m._grp_planner.mem if m._grp_planner is not None else [], min_ttc=out.min_ttc, shield=out.shield, trajectory=out.traj, steer=out.steer, accel=out.accel, cost=out.cost)))
    data = dict(numpy=np.__version__, scipy=scipy.__version__, numba_fast=rollout_st_fast is not None, params=vars(p), rng_normal=np.random.default_rng(2026).normal(size=64), noise=noise_capture, steps=steps)
    target = ROOT / 'handover/vectors/continuous.json'
    target.write_text(json.dumps(convert(data), ensure_ascii=False, separators=(',', ':'), allow_nan=False)+'\n', encoding='utf-8', newline='\n')
    print(target)


def run_boundaries():
    from mppi_racer.stuck_release import ShieldStuckRelease, EscapeConfig
    theta = np.linspace(0, 2*np.pi, 120, endpoint=False)
    tr = Track(10*np.cos(theta), 10*np.sin(theta), np.full(120, 4.), np.full(120, 2.), np.full(120, 2.))
    state = np.array([tr.x[0], tr.y[0], tr.psi[0], 0.])
    obs = np.array([[1., 1.3, -.2, .2, 0., 0.]])
    e = ShieldStuckRelease(EscapeConfig(), .155, .29, .25, .33, 1.5, .5)
    e.observe(0.)
    history = []
    for i in range(82):
        value = e.consider(i*.025, state, 0., 0., 0., True, 1., .2, obs, tr)
        history.append(dict(t=i*.025, result=value, active=e.active, details=dict(e.last_details)))
    assert any(h['active'] for h in history)
    released = e.consider(2.05, state, 0., 0., 0., False, 1., .2, obs, tr)
    assert released is None and not e.active
    ttc_inputs = np.array([.499999, .5, .500001])
    data = dict(shield_floor=.5, shield_cases=[dict(ttc=x, active=bool(x < .5), command=costs.shield_command(2., 3., 1.5, 0) if x < .5 else 3.) for x in ttc_inputs], escape_input=dict(state=state, obstacles=obs, steer=0., accel=1., ttc=.2, observed_speed=0.), escape_history=history, reset_after_shield_off=dict(result=released, active=e.active))
    (ROOT / 'handover/vectors/boundaries.json').write_text(json.dumps(convert(data), ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8', newline='\n')


if __name__ == '__main__':
    run('clear', [])
    run('obstacle', [[1.8, 2.1, -.2, .2, 0., 0.]])
    run_continuous()
    run_boundaries()
