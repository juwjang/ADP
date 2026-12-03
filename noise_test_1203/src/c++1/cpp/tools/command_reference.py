"""Write build-local samples from the original Phase 1 functions, using fixed seconds."""
import argparse
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "python_reference"))
from mppi_racer.command import SteeringObserver, speed_command, lowpass, predict_state


def samples(fn, arguments):
    rows = []
    for args in arguments:
        result = fn(*args)
        if fn is predict_state:
            state, steer = result
            result = [*state.tolist(), steer]
        rows.append(dict(args=args, expected=result))
    return dict(function=fn.__name__, rows=rows)


def observer(rate, events):
    obs = SteeringObserver(rate)

    def snapshot():
        return dict(rate=obs.rate, angle=obs.angle, target=obs.target, time=obs.time)

    initial = snapshot()
    steps = []
    for now, target in events:
        if target is None:
            result = obs.estimate(now)
        else:
            result = obs.command(target, now)
        steps.append(dict(now=now, target=target, result=result, state=snapshot()))
    return dict(function="observer", initial=initial, steps=steps)


def cases():
    limits = (.33, 10., .4189, 3.2)
    s = [1., 2., 0., 5.]
    return {
        "zero_acceleration_commands_current_speed": samples(speed_command, [(3., 0., 4., 20., 10.)]),
        "acceleration_uses_accel_gain": samples(speed_command, [(3., 2., 4., 20., 10.)]),
        "braking_uses_brake_gain": samples(speed_command, [(3., -4., 4., 20., 10.)]),
        "command_is_clipped_to_zero_and_v_max": samples(speed_command, [
            (.1, -8., 4., 20., 10.), (9.9, 8., 4., 20., 10.)]),
        "lowpass_alpha_one_is_identity_and_alpha_half_averages": samples(lowpass, [
            (.3, -.1, alpha) for alpha in (1., .5, 0.)]),
        "predict_state_zero_delay_returns_input_and_straight_motion_advances": samples(predict_state, [
            (s, .05, .1, 0., 0., *limits), (s, 0., 0., 2., .1, *limits)]),
        "new_command_does_not_act_during_previous_interval": observer(2., [
            (10., .4), (10.1, None), (10.15, -.4), (10.2, None)]),
        "observer_reaches_target_without_overshoot_after_long_interval": observer(3.2, [
            (1., .1), (2., None), (2.1, None)]),
        "mixed_clock_replay": observer(2., [
            (0., None), (0., .5), (.0625, -.5), (.0625, None), (.125, None),
            (.0625, None), (.09375, None), (.09375, .25), (.09375, -.25),
            (.1875, None), (1., None), (1.1, .5), (2., None)]),
        "turning_prediction_and_negative_delay": samples(predict_state, [
            ([-1., 2., .4, 9.9], -.08, 1., 5., delay, *limits)
            for delay in (-.1, .025, .2)] + [
            ([.1, -.2, -.3, .1], .05, -.8, -8., .1, *limits)]),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.parse_args().output.write_text(json.dumps(cases(), allow_nan=False))
