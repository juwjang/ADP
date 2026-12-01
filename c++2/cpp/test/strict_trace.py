# Adapted from A 2d212833 joint-verification-20261201/strict.py.
"""Audit stored B traces. Only documented NaN-enabled fields may opt in (none here)."""
import argparse
import hashlib
import json
import math
import tempfile
from pathlib import Path

import numpy as np


EXACT = {"n", "sides", "shield", "projection_idx", "obs_mode", "group_present", "idx"}
SCENARIOS = {"clear": 1, "obstacle": 1, "continuous": 30, "narrow": 7}


def matches(actual, reference, allow_nan=False):
    finite = np.isfinite(actual) & np.isfinite(reference)
    ok = (np.isposinf(actual) & np.isposinf(reference)) | (np.isneginf(actual) & np.isneginf(reference))
    if allow_nan:
        ok |= np.isnan(actual) & np.isnan(reference)
    a, r = actual[finite], reference[finite]
    with np.errstate(over="ignore"):
        ok[finite] = np.abs(a - r) <= 1e-12 + 1e-9 * np.abs(r)
    return ok


def equal(a, b, key, exact):
    if exact:
        return (~np.isnan(a)) & (~np.isnan(b)) & (a.view(np.uint64) == b.view(np.uint64))
    if key in EXACT:
        return np.isfinite(a) & np.isfinite(b) & (a == b)
    ok = matches(a, b)
    if key in ("memory", "side_memory"):
        positions = slice(2, None, 3) if key == "memory" else slice(6, None, 8)
        ok[positions] = np.isfinite(a[positions]) & (a[positions] == b[positions])
    return ok


class Trace:
    def __init__(self, prefix):
        self.frames = json.loads(prefix.with_suffix(".json").read_text())
        self.file = prefix.with_suffix(".bin")
        assert isinstance(self.frames, list)
        assert self.file.stat().st_size > 0 and self.file.stat().st_size % 8 == 0
        self.data = np.memmap(self.file, dtype="<f8", mode="r")

    def read(self, frame, key):
        d = self.frames[frame][key]
        assert isinstance(d, dict) and set(d) == {"offset", "size", "shape"}
        start, n, shape = d["offset"], d["size"], d["shape"]
        assert isinstance(shape, list)
        assert all(type(v) is int and v >= 0 for v in [start, n, *shape])
        assert n == math.prod(shape) and start + n <= self.data.size, (frame, key, d)
        return self.data[start:start + n].reshape(shape)


def compare(actual, ref, count, exact):
    a, r = Trace(actual), Trace(ref)
    assert count > 0 and len(a.frames) == len(r.frames) == count, (actual, "frames")
    maxima, nonfinite, elements = {}, {}, 0
    for i, (fa, fr) in enumerate(zip(a.frames, r.frames)):
        assert fa.keys() == fr.keys(), (actual, i, "field set", fa.keys() ^ fr.keys())
        assert isinstance(fa, dict) and fa, (actual, i, "empty frame")
        for key in fa:
            av, rv = a.read(i, key), r.read(i, key)
            assert av.shape == rv.shape, (actual, i, key, av.shape, rv.shape)
            x, y = av.ravel(), rv.ravel()
            ok = equal(x, y, key, exact)
            if not np.all(ok):
                j = int(np.flatnonzero(~ok)[0])
                raise ValueError((actual.name, i, key, np.unravel_index(j, av.shape), x[j], y[j],
                                  float(abs(x[j]-y[j])) if np.isfinite([x[j], y[j]]).all() else "nonfinite"))
            finite = np.isfinite(x) & np.isfinite(y)
            maxima[key] = max(maxima.get(key, 0.), float(np.max(np.abs(x[finite] - y[finite]), initial=0)))
            nonfinite[key] = nonfinite.get(key, 0) + int((~finite).sum())
            elements += len(x)
    result = dict(callbacks=count, elements=elements, max_abs=maxima, nonfinite=nonfinite)
    if exact:
        hashes = [hashlib.sha256(t.file.read_bytes()).hexdigest() for t in (a, r)]
        assert hashes[0] == hashes[1], (actual, "whole OFF payload", hashes)
        result["sha256"] = hashes[0]
    return result


def selftest():
    assert not equal(np.array([np.nan]),np.array([np.nan]),"speed",True)[0]

    values = [0., np.inf, -np.inf, np.nan]
    for a in values:
        for b in values:
            for allow in (False, True):
                want = a == b or (allow and np.isnan(a) and np.isnan(b))
                assert matches(np.array([a]), np.array([b]), allow)[0] == want
    for val, want in [(1e-12, True), (np.nextafter(1e-12, np.inf), False)]:
        assert matches(np.array([val]), np.array([0.]))[0] == want
    assert matches(np.array([1e5 + 9e-5]), np.array([1e5]))[0]
    assert not matches(np.array([1e5 + 2e-4]), np.array([1e5]))[0]
    for key in EXACT:
        assert not equal(np.array([1.+1e-14]), np.array([1.]), key, False)[0]
    for key, col, width in [("side_memory", 6, 8), ("memory", 2, 3)]:
        a = np.ones(width); a[col] += 1e-14
        assert not equal(a, np.ones(width), key, False)[col]
    assert not equal(np.array([-0.]), np.array([0.]), "speed", True)[0]
    with np.errstate(invalid="ignore"):
        for wrong in (7., -np.inf):
            assert abs(wrong-np.inf) <= 1e-12 + 1e-9*abs(np.inf)
            assert not matches(np.array([wrong]), np.array([np.inf]))[0]
    with tempfile.TemporaryDirectory() as td:
        a, r = [Path(td)/n for n in ("actual","ref")]
        frames = [{"shield": {"offset":0,"size":1,"shape":[]}}]
        for path in (a,r):
            np.ones(1,dtype="<f8").tofile(path.with_suffix(".bin"))
            path.with_suffix(".json").write_text(json.dumps(frames))
        compare(a,r,1,False)
        for bad in ([], [{"sides":frames[0]["shield"]}],
                    [{"shield":dict(frames[0]["shield"],shape=[1])}],
                    [{"shield":dict(frames[0]["shield"],offset=-1)}],
                    [{"shield":dict(frames[0]["shield"],size=2)}],
                    [{"shield":dict(frames[0]["shield"],offset=True)}],
                    [{"shield":dict(frames[0]["shield"],shape=[-1])}],
                    [{"shield":dict(frames[0]["shield"],offset=1)}]):
            a.with_suffix(".json").write_text(json.dumps(bad))
            try:
                compare(a,r,1,False)
            except AssertionError:
                continue
            raise AssertionError(("accepted invalid frame/field/shape/offset",bad))
    print("PASS original false positives reproduced and rejected; frame count, keys, shape and offset negatives")
    print("PASS 32 finite/inf/NaN policy cases, tolerance boundaries, exact fields, memory signs, OFF signed zero")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("traces", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    selftest()
    summary = {}
    for case, n in SCENARIOS.items():
        for mode, x, y in [("off","new","old"), ("y","y_cpp","y_python"), ("yclip","yclip_cpp","yclip_python")]:
            summary[case+"_"+mode] = compare(args.traces/(case+"_"+x), args.traces/(case+"_"+y), n, mode == "off")
    with args.output.open("x") as f:
        json.dump(summary, f, indent=2)
    print("PASS all 12 scenario/mode pairs", args.output)
