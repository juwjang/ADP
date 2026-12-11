"""Record full outputs for the original 13 tests and targeted ST boundary cases."""
import argparse
import ast
import functools
import inspect
import json
from pathlib import Path
import runpy
import sys

import numpy as np

reference = Path(__file__).resolve().parents[2] / "python_reference"
sys.path.insert(0, str(reference))
from mppi_racer import model


def scalar_fast_reference():
    # Evaluate the original scalar kernel body when the optional JIT is absent.
    tree = ast.parse(Path(model.__file__).read_text())
    functions = {n.name: n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)}
    kernel = functions["_st_kernel"]
    kernel.decorator_list = []
    module = ast.Module(body=[kernel, functions["rollout_st_fast"]], type_ignores=[])
    scope = dict(vars(model))
    exec(compile(module, model.__file__, "exec"), scope)
    return scope["rollout_st_fast"]


def encode(value):
    if isinstance(value, (np.ndarray, np.generic)):
        return encode(value.tolist())
    if isinstance(value, list):
        return [encode(v) for v in value]
    if isinstance(value, dict):
        return {k: encode(v) for k, v in value.items()}
    if isinstance(value, float) and not np.isfinite(value):
        return str(value)
    return value


def generate():
    cases = {}
    active = []
    jit = model.rollout_st_fast is not None
    if not jit:
        model.rollout_st_fast = scalar_fast_reference()

    def record(fn):
        signature = inspect.signature(fn)

        @functools.wraps(fn)
        def wrapper(*args, **kwargs):
            bound = signature.bind(*args, **kwargs)
            default_steps = "substeps" not in bound.arguments
            bound.apply_defaults()
            result = fn(*args, **kwargs)
            traj, steer = (result, None) if fn.__name__ == "rollout" else result
            active.append(encode(dict(fn=fn.__name__, args=dict(bound.arguments),
                                      default_steps=default_steps, traj=traj, steer=steer)))
            return result
        return wrapper

    for name in ("rollout", "rollout_with_steering_lag", "rollout_st", "rollout_st_fast"):
        setattr(model, name, record(getattr(model, name)))

    suite = runpy.run_path(str(reference / "test/test_model.py"))
    for name, test in suite.items():
        if name.startswith("test_"):
            active = cases[name[5:]] = []
            test()

    def st_case(name, speed, controls, dt=.005, **overrides):
        nonlocal active
        active = cases[name] = []
        for fn in (model.rollout_st, model.rollout_st_fast):
            fn([.2, -.1, .3, speed], .07, controls, dt, 10., .4189, 3.2, **overrides)

    one = np.array([[[.3, 20.]]])
    for boundary, label in ((.5, "dynamic"), (model.ST_PARAMS["v_switch"], "power")):
        for speed, side in ((np.nextafter(boundary, -np.inf), "below"),
                            (boundary, "equal"), (np.nextafter(boundary, np.inf), "above")):
            st_case(label + "_" + side, speed, one, substeps=1, yaw_rate0=.8, beta0=-.2)
    controls = np.array([[[.5, 8.], [-.5, -8.]], [[-.7, -8.], [.7, 8.]]])
    st_case("substep_crossing", .49, controls, dt=.02, substeps=2, yaw_rate0=.13, beta0=.23)
    st_case("power_crossing", 7.31, controls, dt=.02, substeps=2)
    st_case("braking_crossing", .51, controls, dt=.02, substeps=2, beta0=-.12)
    # Repeat controls at the substep period to expose each Euler boundary
    # without resetting yaw rate or beta between the substeps.
    for name in ("substep_crossing", "braking_crossing", "power_crossing"):
        for coarse in cases[name]:
            args = dict(coarse["args"])
            steps = args["substeps"]
            args.update(dt=args["dt"]/steps, substeps=1,
                        controls=np.repeat(args["controls"], steps, axis=1))
            fn = getattr(model, coarse["fn"]).__wrapped__
            fine, _ = fn(**args)
            speed = fine[:, :-1, 3]
            coarse["substep_dynamic"] = (speed >= .5).tolist()
            coarse["substep_power"] = (speed > model.ST_PARAMS["v_switch"]).tolist()
    st_case("different_defaults", 4., controls)
    params = dict(mu=.94, c_sf=4.3, c_sr=5.1, lf=.15, lr=.19, h=.08, m=3.6,
                  inertia=.052, v_switch=4.1, a_max=7.5)
    for steps in (1, 2):
        st_case("custom_" + str(steps), 4.11, controls, substeps=steps, params=params,
                yaw_rate0=0., beta0=0.)
    st_case("yaw_only", 3., controls, substeps=2, yaw_rate0=0.)
    st_case("beta_only", 3., controls, substeps=2, beta0=0.)
    st_case("speed_limits", 5., np.tile([[[.8, 20.]], [[-.8, -20.]]], (1, 30, 1)),
            dt=.05, substeps=2, params={"v_switch": 2e1}, yaw_rate0=0., beta0=0.)
    st_case("nonfinite", 2., np.array([[[np.nan, 0.], [0., np.nan]]]), substeps=2)
    return dict(fast_reference="numba-jit" if jit else "original-kernel-without-jit", cases=cases)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    path = parser.parse_args().output
    data = generate()
    print("Model fast reference:", data["fast_reference"])
    path.write_text(json.dumps(data, allow_nan=False, separators=(",", ":")))
