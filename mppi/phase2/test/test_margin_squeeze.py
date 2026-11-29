import numpy as np
from mppi_racer import costs
from mppi_racer.mppi import MPPI, MPPIParams
from test_mppi import make_track, state_on_track


def test_sufficient_room_preserves_cost_and_target():
    tr = make_track(half=1.5)
    obs = np.array([[5., 5.3, -.15, .15, 0., 0.]])
    p = MPPIParams(margin_squeeze=1, obs_margin_d=.4)
    margins = MPPI(tr, p)._obstacle_margins(obs)
    right, left = margins
    np.testing.assert_array_equal(right, [.4])
    np.testing.assert_array_equal(left, [.4])
    for sign in (-1, 1):
        a = costs.side_targets(obs, tr, p.half_width, margins, .15, p.bounds_margin, sign=[sign])
        b = costs.side_targets(obs, tr, p.half_width, .4, .15, p.bounds_margin, sign=[sign])
        assert a.tobytes() == b.tobytes()


def test_hairpin_formula_and_floor_per_side():
    tr = make_track(half=1.5)
    tr.d_right[:] = .762  # bounds margin .1, obstacle edge -.15 => room .512
    tr.d_left[:] = 1.03   # bounds margin .1, obstacle edge  .15 => room .78
    obs = np.array([[5., 5.3, -.15, .15, 0., 0.], [7., 7.3, -.8, .8, 0., 0.]])
    p = MPPIParams(margin_squeeze=1, obs_margin_d=.4, squeeze_slack=.04, squeeze_floor_d=.1)
    right, left = MPPI(tr, p)._obstacle_margins(obs)
    np.testing.assert_allclose(right, [.162, .1], atol=1e-12)
    np.testing.assert_allclose(left, [.4, .1], atol=1e-12)
    for sign, expected in ((-1, -.15 - (.155 + .162 + .0)), (1, .15 + (.155 + .4 + .0))):
        target = costs.side_targets(obs[:1], tr, p.half_width, (right[:1], left[:1]), 0., p.bounds_margin, sign=[sign])
        np.testing.assert_allclose(target, [expected], atol=1e-12)


def test_disabled_matches_original_stage_and_command():
    tr = make_track(half=.85)
    obs = np.array([[2.,2.3,-.15,.15,0.,0.]])
    common = dict(samples=32, horizon=6, obs_margin_d=.4, side_pref_w=10.)
    for keep in (0, 1):
        a = MPPI(tr, MPPIParams(**common, side_keep=keep), seed=42)
        b = MPPI(tr, MPPIParams(**common, side_keep=keep, margin_squeeze=0, squeeze_floor_d=.01, squeeze_slack=.3), seed=42)
        ra = a.step(state_on_track(1.), obs); rb = b.step(state_on_track(1.), obs)
        assert (ra.steer, ra.accel, ra.speed, ra.cost) == (rb.steer, rb.accel, rb.speed, rb.cost)
        assert np.array_equal(ra.traj, rb.traj)


def test_effective_margin_reaches_cost_and_side_targets_with_memory():
    tr = make_track(half=1.5)
    tr.d_right[:] = .762
    tr.d_left[:] = 1.03
    obs = np.array([[2., 2.3, -.15, .15, 0., 0.]])
    originals = costs.obstacle_cost, costs.side_targets
    for keep in (0, 1):
        seen = []
        def record_cost(a, b, gap, ms, md, *args, **kwargs):
            seen.append(('cost', np.asarray(md).copy()))
            return originals[0](a, b, gap, ms, md, *args, **kwargs)
        def record_target(o, track, hw, md, *args, **kwargs):
            seen.append(('target', md))
            return originals[1](o, track, hw, md, *args, **kwargs)
        try:
            costs.obstacle_cost, costs.side_targets = record_cost, record_target
            p = MPPIParams(samples=2, horizon=2, obs_margin_d=.4, margin_squeeze=1, side_pref_w=10., side_keep=keep)
            ctrl = MPPI(tr, p, seed=3)
            original_frenet = ctrl._frenet
            def fixed_frenet(traj, idx0):
                idx, s, d = original_frenet(traj, idx0)
                d[:] = np.array([[-.2, 0.], [.2, -.2]])[:len(d)]
                return idx, s, d
            ctrl._frenet = fixed_frenet
            ctrl.step(state_on_track(1.), obs)
        finally:
            costs.obstacle_cost, costs.side_targets = originals
        cost_margin = next(value for name, value in seen if name == 'cost')
        np.testing.assert_allclose(cost_margin[..., 0], [[.162, .4], [.4, .162]], atol=1e-12)
        for name, value in seen:
            if name == 'target':
                np.testing.assert_allclose(value[0], [.162], atol=1e-12)
                np.testing.assert_allclose(value[1], [.4], atol=1e-12)
