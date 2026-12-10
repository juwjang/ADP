"""Time unmodified installed planner callbacks; do not change their return values.

The measured interval includes the original callback, including its marker and
waypoint publications, and excludes this wrapper's JSON serialization/publication.
"""
import functools
import importlib
import json
import sys
import time
from std_msgs.msg import String


def main():
    kind = sys.argv.pop(1)
    headless='--headless-markers' in sys.argv
    if headless:sys.argv.remove('--headless-markers')
    if kind == 'state_machine':
        module = importlib.import_module('state_machine.state_machine')
        cls, method = module.StateMachine, 'main_loop_callback'
    elif kind == 'spline_planner':
        module = importlib.import_module('spline_planner.spline_planner')
        cls, method = module.ObstacleSpliner, 'spliner_loop'
    else:
        raise ValueError(kind)
    if headless and kind=='state_machine':
        original_publish=cls._pub_local_waypoints
        def headless_publish(self,wpts):
            if self.vis_loc_wpnt_pub.get_subscription_count():return original_publish(self,wpts)
            wpts.header.stamp=self.get_clock().now().to_msg();wpts.header.frame_id='map'
            if wpts.wpnts:self.loc_wpnt_pub.publish(wpts)
        cls._pub_local_waypoints=headless_publish
    original = getattr(cls, method)

    @functools.wraps(original)
    def measured(self, *args, **kwargs):
        if not hasattr(self, '_evidence_timing_pub'):
            self._evidence_timing_pub = self.create_publisher(String, '/evidence/planner_timing', 100)
            self._evidence_tick = 0
            self._evidence_last = None
        now = time.monotonic()
        gap = None if self._evidence_last is None else (now - self._evidence_last) * 1000
        self._evidence_last = now
        start = time.perf_counter();cpu_start=time.process_time()
        result = original(self, *args, **kwargs)
        elapsed = (time.perf_counter() - start) * 1000
        self._evidence_tick += 1
        self._evidence_timing_pub.publish(String(data=json.dumps(dict(
            component=kind, tick=self._evidence_tick, compute_ms=elapsed,cpu_ms=(time.process_time()-cpu_start)*1000,headless_markers=headless,
            callback_interval_ms=gap, original_source=module.__file__,
            scope='complete original callback, including markers; wrapper publication excluded'))))
        return result

    setattr(cls, method, measured)
    module.main()


if __name__ == '__main__':
    main()
