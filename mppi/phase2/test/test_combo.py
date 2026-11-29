import importlib.util
import json
import pathlib
import struct
import numpy as np
from mppi_racer.group_plan import GroupPlanner
from mppi_racer.track import Track
from mppi_racer.mppi import MPPI, MPPIParams
from test_group_pair import Straight, OBSTACLES


def packed(p):
    return None if p is None else (p['sides'], struct.pack('d', p['cost']), p['knots_s'].tobytes(), p['knots_d'].tobytes())


def candidates(gp, s, d, v, obs):
    gp._car_s = s
    grp = [(float(gp.tr.s_diff(o[0], s)), float(gp.tr.s_diff(o[1], s)), o) for o in obs]
    opts = [(None, {side: t for side in (1, -1) if (t := gp._side_target(o, side)) is not None}) for o in obs]
    return {side: (opts[0][1][side], gp._evaluate(grp, (side,), opts, d, v)[0]) for side in opts[0][1]}


def berlin():
    path = pathlib.Path(r'D:\2-2\ADP\berlin\global_waypoints.json')
    if not path.exists():
        import pytest
        pytest.skip('Berlin waypoint file unavailable')
    w = json.loads(path.read_text(encoding='utf-8'))['global_traj_wpnts_iqp']['wpnts']
    a = [np.array([p[k] for p in w]) for k in ('x_m', 'y_m', 'vx_mps', 'd_left', 'd_right')]
    if np.hypot(a[0][0]-a[0][-1], a[1][0]-a[1][-1]) < 1e-3:
        a = [x[:-1] for x in a]
    return Track(*a)


def test_hairpin():
    tr = berlin(); obs = np.array([[25.376,25.592,-.158,.057,0.,0.]])
    for s,v in ((23.2,2.),(23.7,.8)):
        for c in (.08,.1):
            for ramp in (0,1):
                gp = GroupPlanner(tr,.155,c_min=c,switch_lock=3.,ramp_k=ramp)
                cs = candidates(gp,s,-.05,v,obs)
                result=gp.plan(s,-.05,v,obs)
                print('HAIRPIN',s,v,c,ramp,cs,'selected',result['sides'],result['cost'])
                if c == .1:
                    assert -1 not in cs and result['sides'] == (1,)
                elif s == 23.2:
                    assert result['sides'] == ((1,) if ramp == 0 else (-1,))
                else:
                    assert result['sides'] == (-1,)


def test_straight_symmetry_and_wrap():
    obs=np.array([[2.,2.3,-.15,.15,0.,0.]])
    for d in (0.,.08,-.08):
        for shift in (0.,99.):
            tr=Straight(left=1.1,right=1.1); o=obs.copy(); o[:,:2]=(o[:,:2]+shift)%tr.length
            a=GroupPlanner(tr,.155,ramp_k=0).plan(shift,d,2.,o)
            b=GroupPlanner(tr,.155,ramp_k=1).plan(shift,d,2.,o)
            assert packed(a) == packed(b)
    t=Straight(left=1.1,right=1.1); t.kappa[:]=.45
    a=GroupPlanner(t,.155,ramp_k=1).plan(0,0,2.,obs)
    t2=Straight(left=1.1,right=1.1); t2.kappa[:]=-.45
    b=GroupPlanner(t2,.155,ramp_k=1).plan(0,0,2.,obs)
    print('CURVE MIRROR',a['sides'],a['cost'],b['sides'],b['cost'])
    assert a['sides'] == tuple(-s for s in b['sides'])
    np.testing.assert_allclose(a['cost'],b['cost'],atol=1e-12)


def test_only_gap_with_all_features():
    from test_group_plan import circle
    tr=circle(half=1.3); tr.d_left[:]=.6; tr.d_right[:]=1.3; tr.kappa[:]=0
    obs=OBSTACLES[:2]
    p=MPPIParams(samples=8,horizon=5,grp_plan=1,grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_pair_w=8.)
    controller=MPPI(tr,p,seed=7)
    controller.step(np.array([tr.x[0],tr.y[0],tr.psi[0],2.4]),obs)
    gp=controller._grp_planner
    result=gp.plan(0.,0.,2.4,obs)
    print('ONLY GAP',result['sides'],result['cost'])
    assert gp.merge == gp.ramp_k == 1 and result is not None and result['sides'] == (-1,1)


def test_old_merge_byte_equivalence():
    path=pathlib.Path(__file__).resolve().parents[3] / 'merge' / 'pkg_h4_merge' / 'mppi_racer' / 'group_plan.py'
    if not path.exists():
        import pytest
        pytest.skip('external merge package unavailable')
    spec=importlib.util.spec_from_file_location('original_group_plan',path); mod=importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    obs4=np.vstack([OBSTACLES,[7.2,7.5,.1,.4,0.,0.]])
    for n in range(1,5):
        for mirror in (False,True):
            obs=obs4[:n].copy()
            if mirror: obs[:,2],obs[:,3]=-obs[:,3].copy(),-obs[:,2].copy()
            for merge in (0,1):
                for clip in (0,1,2):
                    kw=dict(merge=merge,clip=clip,clearance=1,pair_w=8.)
                    a=mod.GroupPlanner(Straight(),.155,**kw).plan(0,0,2.4,obs)
                    b=GroupPlanner(Straight(),.155,ramp_k=0,**kw).plan(0,0,2.4,obs)
                    assert packed(a)==packed(b)
