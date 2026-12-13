"""Acceleration -> existing speed-servo target. No sensor/GT or map dependencies."""
import math


def speed_target(estimated_speed,acceleration,max_accel,max_speed,min_speed=-5.,hold_period=None):
    if not all(math.isfinite(x) for x in (estimated_speed,acceleration,max_accel,max_speed,min_speed)):
        raise ValueError('nonfinite speed-interface input')
    if max_accel<=0 or max_speed<=0 or min_speed>=0:
        raise ValueError('invalid physical servo parameters')
    # These gains are the unchanged f110_gym PID law. Acceleration constraints
    # remain in the MPC and simulator. The estimated speed is the only state.
    # The hold inverse uses the forward servo. At exactly zero the plant's
    # initial gain is smaller; using the forward gain makes launch conservative.
    factor=10. if hold_period is not None or estimated_speed>0 else 2.
    denominator=max_speed if acceleration>0 else -min_speed
    gain=factor*max_accel/denominator
    if hold_period is None:increment=acceleration/gain
    else:
        if not math.isfinite(hold_period) or hold_period<=0:raise ValueError('invalid hold period')
        # v(T)=v_cmd+(v(0)-v_cmd)*exp(-gain*T). Match v(0)+a*T.
        increment=acceleration*hold_period/(-math.expm1(-gain*hold_period))
    target=estimated_speed+increment
    return min(max_speed,max(0.,target))
