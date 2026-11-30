"""Generate a build-local Track oracle using the unmodified Phase 1 implementation."""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline

root = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(root / "python_reference"))
from mppi_racer.track import Track, sight_distance


def circle(n, radius, speed, left, right):
    theta = np.linspace(0, 2*np.pi, n, endpoint=False)
    return [radius*np.cos(theta), radius*np.sin(theta),
            np.broadcast_to(speed, n), np.full(n, left), np.full(n, right)]


def reference(args, visibility=False):
    track = Track(*args)
    x, y = args[:2]
    xy = np.column_stack((np.append(x, x[0]), np.append(y, y[0])))
    knots = np.r_[0., np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    spline = CubicSpline(knots, xy, bc_type="periodic")
    # Include the left limit separately: querying exactly L wraps to zero.
    queries = np.r_[track.s, knots, np.nextafter(track.length, 0),
                    -0.031, track.length + 0.031]
    data = dict(inputs=args, length=track.length, spacing=track.spacing, n=track.n,
                queries=queries, derivatives=[spline(queries, k) for k in range(3)])
    for key in ("s", "x", "y", "vx", "d_left", "d_right", "psi", "cos_psi", "sin_psi", "kappa"):
        data[key] = getattr(track, key)
    if visibility:
        data["sight"] = sight_distance(track)
    return data


def projection():
    args = circle(100, 10., 1., 1., 1.)
    tr = Track(*args)
    rng = np.random.default_rng(2026)
    hints = rng.integers(-tr.n, 2*tr.n, size=1024)
    x = tr.x[hints % tr.n] + rng.normal(0, .2, 1024)
    y = tr.y[hints % tr.n] + rng.normal(0, .2, 1024)
    windows = []
    for back, fwd in ((3, 12), (1, 5)):
        cand = (hints[:, None] + np.arange(-back, fwd+1)) % tr.n
        dist = (tr.x[cand]-x[:, None])**2 + (tr.y[cand]-y[:, None])**2
        idx = cand[np.arange(len(hints)), np.argmin(dist, axis=-1)]
        dx, dy = x-tr.x[idx], y-tr.y[idx]
        s = (idx*tr.spacing + dx*tr.cos_psi[idx] + dy*tr.sin_psi[idx]) % tr.length
        d = -dx*tr.sin_psi[idx] + dy*tr.cos_psi[idx]
        windows.append(dict(back=back, fwd=fwd, idx=idx, s=s, d=d))
    return dict(inputs=args, x=x, y=y, hints=hints, windows=windows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    output = parser.parse_args().output
    t = np.linspace(0, 2*np.pi, 80, endpoint=False)
    data = dict(circle=reference(circle(80, 5., 3., 1.2, .8)),
                variable=reference(circle(80, 5., np.where(t < np.pi, 2., 4.), 1.2, .8)),
                nonuniform=reference([[0., 1.2, 3.1, 2.9, -.4], [0., -.5, .1, 2., 1.4],
                                      [2., 3., 1., 4., 5.], [.9, .6, 1., 1.3, .7],
                                      [1.1, .7, .8, 1.2, .6]], True),
                narrow=reference(circle(400, 10., 3., 1.5, 1.5), True),
                wide=reference(circle(400, 10., 3., 9., 9.), True),
                projection=projection())
    output.write_text(json.dumps(data, default=lambda x: x.tolist(), allow_nan=False))


if __name__ == "__main__":
    main()
