"""Compare the actual supplied IQP raceline with two fixed C++ libraries. Save inputs and field-level errors."""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline


def main(wp, out, base, repo):
    out.mkdir()
    sys.path.insert(0,str(base/"a2/mppi/phase2"))
    sys.path.insert(0,str(repo/"joint-verification-20261201"))
    from mppi_racer.track import Track
    from mppi_racer.mppi import MPPI, MPPIParams
    from strict import matches
    rows=json.loads(wp.read_text())["global_traj_wpnts_iqp"]["wpnts"]
    raw=np.array([[w[k] for w in rows] for k in ("x_m","y_m","vx_mps","d_left","d_right")])
    assert np.isfinite(raw).all() and np.all(raw[3:]>=0)
    dup=np.hypot(*(raw[:2,0]-raw[:2,-1]))<1e-3
    inp=raw[:,:-1] if dup else raw
    x,y,v,l,r=inp
    track=Track(*inp); m=MPPI(track,MPPIParams(),seed=2026)
    closed=np.column_stack((np.r_[x,x[0]],np.r_[y,y[0]]))
    knots=np.r_[0.,np.cumsum(np.hypot(*np.diff(closed,axis=0).T))]
    spline=CubicSpline(knots,closed,bc_type="periodic")
    sq=np.r_[(knots[:-1]+knots[1:])/2,0.,np.nextafter(track.length,0.),track.length]
    points=[]; idx=np.arange(track.n)
    for offset in (np.zeros(track.n),track.d_left*.98,-track.d_right*.98):
        points.extend(zip(track.x-np.sin(track.psi)*offset,track.y+np.cos(track.psi)*offset,idx))
    # Inside each resampled interval, away from an artificial equal-distance tie.
    points.extend(zip(.63*track.x+.37*np.roll(track.x,-1),.63*track.y+.37*np.roll(track.y,-1),idx))
    for delta in (-.001,0.,.001):
        points.append((track.x[0]+delta*track.cos_psi[0],track.y[0]+delta*track.sin_psi[0],track.n-1))
    high=np.argsort(np.abs(track.kappa),kind="stable")[-max(1,track.n//20):]
    chosen=np.unique(np.r_[idx[::max(1,track.n//64)],high,0,track.n-1])
    pp=[[track.x[j],track.y[j],track.psi[j],track.vx[j],int(j)] for j in chosen]
    diff=[[0.,0.],[.001,.999],[.999,.001],[1.,0.],[-1.,0.],[.5,0.],[-.5,0.],[2.1,1.9]]
    q=dict(points=[[float(a),float(b),int(j)] for a,b,j in points],spline_s=sq.tolist(),pp=pp,diff_fractions=diff)
    query=out/"queries.json";query.write_text(json.dumps(q))
    px,py,h=np.array(points).T
    pi,ps,pd=track.project(px,py,h.astype(int))
    updated=Track(x,y,.7*v,l,r)
    expected=dict(input=inp,knots=knots,length=track.length,spacing=track.spacing,n=track.n,s=track.s,
                  x=track.x,y=track.y,yaw=track.psi,curvature=track.kappa,speed=track.vx,left=track.d_left,
                  right=track.d_right,xy_between=spline(sq),locate=[track.locate(a,b) for a,b in zip(px,py)],
                  project_idx=pi,project_s=ps,project_d=pd,s_diff=[track.s_diff(a*track.length,b*track.length) for a,b in diff],
                  updated_speed=updated.vx,updated_x=updated.x,updated_y=updated.y,
                  pp_steer=[],pp_target_idx=[],pp_target_xy=[],pp_guided_steer=[])
    for *state,j in pp:
        expected["pp_steer"].append(m.pp_steering_plan(state,0.,j))
        targets=[]
        def guide(s):
            targets.append((j+round(s/track.spacing))%track.n)
            return 0.
        expected["pp_guided_steer"].append(m.pp_steering_plan(state,0.,j,dref=guide))
        expected["pp_target_idx"].append(targets)
        expected["pp_target_xy"].extend(zip(track.x[targets],track.y[targets]))
    metrics={}; first={}
    for phase in (1,2):
        a=base/f"a{phase}/c++1/cpp"
        exe=out/f"geometry{phase}"
        subprocess.run(["g++","-std=c++17","-O3","-DNDEBUG","-fno-fast-math","-ffp-contract=off",
                        "-I"+str(a/"src"),"-I"+str(a/"include"),str(Path(__file__).with_suffix(".cpp")),
                        str(base/f"evidence/release{phase}/a/libmppi_core.a"),"-o",str(exe)],check=True)
        with (out/f"cpp{phase}.json").open("xb") as f:
            subprocess.run([exe,wp,query],stdout=f,check=True)
        actual=json.loads((out/f"cpp{phase}.json").read_text())
        assert actual.keys()==expected.keys()
        metrics[phase]={}
        for k,ref in expected.items():
            a1,b=np.asarray(actual[k]),np.asarray(ref)
            assert a1.shape==b.shape,(phase,k,a1.shape,b.shape)
            a1,b=a1.flatten(),b.flatten()
            ok=(a1==b) if k in ("n","locate","project_idx","pp_target_idx","input") else matches(a1,b)
            err=np.abs(a1-b); nz=b!=0
            metrics[phase][k]=dict(count=len(b),max_abs=float(np.max(err)),max_rel_nonzero=float(np.max(err[nz]/np.abs(b[nz]),initial=0)),failed=int((~ok).sum()))
            if np.any(~ok) and phase not in first:
                ix=int(np.flatnonzero(~ok)[0])
                first[phase]=dict(field=k,index=np.unravel_index(ix,np.asarray(ref).shape) if np.asarray(ref).ndim else [],
                                  actual=float(a1[ix]),reference=float(b[ix]),absolute_error=float(err[ix]))
    bit_equal=(out/"cpp1.json").read_bytes()==(out/"cpp2.json").read_bytes()
    result=dict(input_sha256=hashlib.sha256(wp.read_bytes()).hexdigest(),raw=len(rows),trimmed=len(x),duplicate=bool(dup),
                length=track.length,resampled=track.n,project_points=len(points),pp_states=len(pp),spline_queries=len(sq),
                phase_outputs_identical=bit_equal,first_mismatch=first,fields=metrics)
    (out/"results.json").write_text(json.dumps(result,indent=2,default=int))
    print({k:v for k,v in result.items() if k!="fields"})
    return bool(first) or not bit_equal


if __name__=="__main__":
    p=argparse.ArgumentParser()
    for name in ("waypoints","output","worktrees","repo"): p.add_argument(name,type=Path)
    a=p.parse_args();sys.exit(main(a.waypoints,a.output,a.worktrees,a.repo))
