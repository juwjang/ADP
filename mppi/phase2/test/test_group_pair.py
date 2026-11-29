import hashlib
import numpy as np
from mppi_racer.group_plan import GroupPlanner

class Straight:
    length = 100.0
    spacing = 0.1
    n = 1000
    def __init__(self, left=1.1, right=2.2):
        self.d_left = np.full(self.n, left)
        self.d_right = np.full(self.n, right)
        self.kappa = np.zeros(self.n)
    def s_diff(self, a, b):
        return (a - b + self.length / 2) % self.length - self.length / 2

OBSTACLES = np.array([[4., 4.3, -.05, .25, 0., 0.],
                      [5.5, 5.8, -1.05, -.75, 0., 0.],
                      [6., 6.3, -.35, -.05, 0., 0.]])

def plan(weight, obs=OBSTACLES, tr=None):
    return GroupPlanner(tr or Straight(), .155, pair_w=weight).plan(0, 0, 2.4, obs)

def test_zero_matches_original_byte_for_byte():
    # SHA-256 of concatenated knots arrays from the unmodified original implementation.
    cases = [(OBSTACLES, (-1, 1, -1), '8d795d6ca536c817aaef4fb93e2796a0bf2afd2bd844f9706233f8265a8d03f2'),
             (OBSTACLES[:2], (-1, 1), '08138c24810ce689ad2e898d1743a65bd7295a03c9cdfabd1fa3224497dd8c15'),
             (OBSTACLES[:1], (-1,), 'd4e8135eb2e7b460bc846f74d7fb23774eda83d2763325ddb91326f4393bfaeb'),
             (OBSTACLES[1:], (1, -1), 'edb14a2eef6164f35d219ada6468c63ed27790c95637f50042cb3d0374dd0b46')]
    for obs, sides, digest in cases:
        result = plan(0, obs)
        assert result['sides'] == sides
        assert hashlib.sha256(result['knots_s'].tobytes() + result['knots_d'].tobytes()).hexdigest() == digest

def test_three_obstacle_scene_and_monotonicity():
    weights = [0, 2, 4, 8, 200, 270, 400, 1000]
    results = [plan(w) for w in weights]
    assert results[0]['sides'] == (-1, 1, -1)
    assert results[3]['sides'] == (-1, 1, -1)  # Existing shift costs dominate at weight 8.
    assert results[-1]['sides'][1] == -1
    # Minimum pair-penalty slope cannot increase as its weight increases.
    slopes = []
    for result in results:
        gp0, gp1 = GroupPlanner(Straight(), .155), GroupPlanner(Straight(), .155, pair_w=1)
        grp = [(o[0], o[1], o) for o in OBSTACLES]
        opts = [(None, {s: gp0._side_target(o, s) for s in (1, -1)}) for o in OBSTACLES]
        gp0._car_s = gp1._car_s = 0.
        combo = result['sides']
        slopes.append(gp1._evaluate(grp, combo, opts, 0, 2.4)[0] - gp0._evaluate(grp, combo, opts, 0, 2.4)[0])
    assert all(a + 1e-10 >= b for a, b in zip(slopes, slopes[1:]))

def test_wide_gap_keeps_between_combination():
    obs = OBSTACLES[:2].copy()
    obs[1, 2:4] = [-1.55, -1.25]  # width 1.2 m
    a, b = plan(0, obs), plan(8, obs)
    assert a['sides'] == b['sides'] == (-1, 1)
    assert a['cost'] == b['cost']

def test_only_gap_remains_available():
    tr = Straight(left=.6, right=1.3)
    result = plan(8, OBSTACLES[:2], tr)
    assert result is not None and result['sides'] == (-1, 1)

def test_pair_formula_and_both_orderings():
    def extra(obs, combo, gap=4.):
        grp = [(o[0], o[1], o) for o in obs]
        a, b = GroupPlanner(Straight(), .155, gap=gap), GroupPlanner(Straight(), .155, gap=gap, pair_w=8)
        a._car_s = b._car_s = 0.
        opts = [(None, {s: a._side_target(o, s) for s in (1, -1)}) for o in obs]
        return b._evaluate(grp, combo, opts, 0, 2.4)[0] - a._evaluate(grp, combo, opts, 0, 2.4)[0]
    obs = OBSTACLES[:2].copy()
    assert abs(extra(obs, (-1, 1)) - 8 * .22 * .7) < 1e-10
    mirrored = obs.copy(); mirrored[:, 2] = -obs[:, 3]; mirrored[:, 3] = -obs[:, 2]
    assert abs(extra(mirrored, (1, -1)) - 8 * .22 * .7) < 1e-10
    close = obs.copy(); close[1, 2:4] = [-.45, -.15]; close[1, :2] = [4.2, 4.5]
    assert abs(extra(close, (-1, 1)) - 8.) < 1e-10
    assert abs(extra(obs, (1, 1))) < 1e-10

def test_mppi_passes_pair_weight_to_planner():
    from mppi_racer.mppi import MPPI, MPPIParams
    from mppi_racer.track import Track
    theta = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    tr = Track(10 * np.cos(theta), 10 * np.sin(theta), vx=np.full(400, 3.),
               d_left=np.full(400, 1.1), d_right=np.full(400, 2.2))
    state = np.array([tr.x[0], tr.y[0], tr.psi[0], 2.4])
    controller = MPPI(tr, MPPIParams(samples=8, grp_plan=1, grp_pair_w=8.), seed=0)
    controller.step(state, OBSTACLES)
    assert controller._grp_planner is not None
    assert controller._grp_planner.pair_w == 8.
