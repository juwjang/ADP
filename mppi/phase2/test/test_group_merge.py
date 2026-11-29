import json, pathlib, struct, sys
sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import numpy as np
from mppi_racer.group_plan import GroupPlanner
from test_group_pair import Straight, OBSTACLES
def result_bytes(p):
    return None if p is None else (p['sides'], struct.pack('d', p['cost']), p['knots_s'].tobytes(), p['knots_d'].tobytes())
def mirror(obs):
    out = obs.copy(); out[:, 2], out[:, 3] = -obs[:, 3], -obs[:, 2]; return out

def test_merge_zero_matches_pair_bytes():
    four = np.vstack([OBSTACLES, [7.2, 7.5, .1, .4, 0, 0]])
    baselines = iter(json.loads((pathlib.Path(__file__).parent / 'merge_pair_baselines.json').read_text(encoding='utf-8')))
    for obs in (OBSTACLES[:1], OBSTACLES[:2], OBSTACLES, four, mirror(OBSTACLES), mirror(four)):
        for clip in (0, 1, 2):
            for clearance in (0, 1):
                kw = dict(clip=clip, clearance=clearance, switch=1, pair_w=8.)
                new = GroupPlanner(Straight(), .155, merge=0, **kw)
                result = result_bytes(new.plan(0, 0, 2.4, obs))
                actual = None if result is None else [list(result[0]), *[v.hex() for v in result[1:]]]
                assert actual == next(baselines)

def test_cluster_and_mirror_choose_outer_run():
    cases = ((OBSTACLES, Straight(left=.6), (-1, 1, -1), (-1, -1, -1)), (mirror(OBSTACLES), Straight(left=2.2, right=.6), (1, -1, 1), (1, 1, 1)))
    for obs, track, gap, outer in cases:
        old = GroupPlanner(track, .155, merge=0).plan(0, 0, 2.4, obs)
        gp = GroupPlanner(track, .155, merge=1); new = gp.plan(0, 0, 2.4, obs)
        assert old['sides'] == gap and abs(old['cost'] - 260.865063) < 1e-6
        assert new['sides'] == outer
        grp = [(o[0], o[1], o) for o in obs]
        opts = [(None, {s: gp._side_target(o, s) for s in (1, -1)}) for o in obs]
        assert new['cost'] < gp._evaluate(grp, gap, opts, 0, 2.4)[0]
        assert np.all(new['knots_d'][1:-1] == new['knots_d'][1])

def test_alternating_forced_sides_and_only_gap():
    track = Straight(left=1.1, right=1.1)
    obs = np.array([[4.,4.3,.45,.95,0,0],[5.5,5.8,-.95,-.45,0,0],[7.,7.3,.45,.95,0,0]])
    a = GroupPlanner(track, .155, merge=0).plan(0, 0, 2.4, obs)
    b = GroupPlanner(track, .155, merge=1).plan(0, 0, 2.4, obs)
    assert a is not None and b is not None and a['sides'] == b['sides'] == (-1, 1, -1)
    p = GroupPlanner(Straight(left=.6, right=1.3), .155, merge=1, pair_w=8).plan(0, 0, 2.4, OBSTACLES[:2])
    assert p is not None and p['sides'] == (-1, 1)

def test_single_obstacle_identical_with_options():
    for clip in (0, 1, 2):
        for clearance in (0, 1):
            kw = dict(clip=clip, clearance=clearance, switch=1, pair_w=8.)
            a = GroupPlanner(Straight(), .155, merge=0, **kw).plan(0, 0, 2.4, OBSTACLES[:1])
            b = GroupPlanner(Straight(), .155, merge=1, **kw).plan(0, 0, 2.4, OBSTACLES[:1])
            assert result_bytes(a) == result_bytes(b)

def test_mppi_merge_parameter_reaches_planner():
    from mppi_racer.mppi import MPPI, MPPIParams
    from mppi_racer.track import Track
    theta = np.linspace(0, 2*np.pi, 400, endpoint=False)
    tr = Track(10*np.cos(theta), 10*np.sin(theta), vx=np.full(400,3.), d_left=np.full(400,1.1), d_right=np.full(400,2.2))
    controller = MPPI(tr, MPPIParams(samples=8, grp_plan=1, grp_merge=1), seed=0)
    controller.step(np.array([tr.x[0],tr.y[0],tr.psi[0],2.4]), OBSTACLES)
    assert controller._grp_planner.merge == 1

def test_runs_break_at_opposite_side_and_clip_uses_merged_target():
    obs = np.vstack([OBSTACLES, [7.2, 7.5, .1, .4, 0, 0]])
    gp = GroupPlanner(Straight(), .155, merge=1, clip=1)
    gp._car_s = 0.
    grp = [(o[0], o[1], o) for o in obs]
    opts = [(None, {s: gp._side_target(o, s) for s in (1, -1)}) for o in obs]
    cost, feasible, knots = gp._evaluate(grp, (-1, -1, 1, 1), opts, 0, 2.4)
    assert feasible and np.isfinite(cost)
    ds = [d for _, d in knots]
    assert ds[1] == ds[2] == ds[3] == ds[4] == min(opts[0][1][-1][0], opts[1][1][-1][0])
    assert ds[5] == ds[6] == ds[7] == ds[8] == max(opts[2][1][1][0], opts[3][1][1][0])

def test_merged_extra_clearance_is_capped_by_preference():
    obs = OBSTACLES[:2]
    gp = GroupPlanner(Straight(left=.6), .155, merge=1, w_clear=2.)
    gp._car_s = 0.
    grp = [(o[0], o[1], o) for o in obs]
    opts = [(None, {s: gp._side_target(o, s) for s in (1, -1)}) for o in obs]
    cost = gp._evaluate(grp, (-1, -1), opts, 0, 2.4)[0]
    gp.w_clear = 0.
    assert cost == gp._evaluate(grp, (-1, -1), opts, 0, 2.4)[0]
