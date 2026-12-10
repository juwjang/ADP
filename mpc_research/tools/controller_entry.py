"""External A/B/new MPC profiling. No GT subscription and one original drive publisher."""
import importlib
import json
import sys
import time
import numpy as np
import osqp
from std_msgs.msg import String

CONTEXT=None
setup_original=osqp.OSQP.setup
update_original=osqp.OSQP.update
solve_original=osqp.OSQP.solve


def setup(self,*args,**kwargs):
    start=time.perf_counter()
    if CONTEXT is not None:CONTEXT['matrix_build_ms']=(start-CONTEXT['_begin'])*1000
    result=setup_original(self,*args,**kwargs)
    if CONTEXT is not None:CONTEXT['solver_setup_update_ms']=(time.perf_counter()-start)*1000
    return result


def update(self,*args,**kwargs):
    start=time.perf_counter()
    if CONTEXT is not None:CONTEXT['matrix_build_ms']=(start-CONTEXT['_begin'])*1000
    result=update_original(self,*args,**kwargs)
    if CONTEXT is not None:CONTEXT['solver_setup_update_ms']=(time.perf_counter()-start)*1000
    return result


def solve(self,*args,**kwargs):
    start=time.perf_counter();result=solve_original(self,*args,**kwargs)
    if CONTEXT is not None:
        CONTEXT['solver_solve_wall_ms']=(time.perf_counter()-start)*1000
        CONTEXT['_solve_end']=time.perf_counter()
    return result


class Capture:
    def __init__(self,publisher):self.publisher=publisher;self.last=None
    def publish(self,message):self.last=message;return self.publisher.publish(message)
    def __getattr__(self,name):return getattr(self.publisher,name)


def main():
    variant=sys.argv.pop(1)
    headless='--headless-markers' in sys.argv
    if headless:sys.argv.remove('--headless-markers')
    module={'original':'original_mpc.mpc_controller.node','optimized':'optimized_mpc.node','recovery':'recovery_mpc.node','n4':'n4_mpc.node'}[variant]
    node_module=importlib.import_module(module);cls=node_module.MPCNode
    core_cls=node_module.BicycleMPC
    core_original=core_cls.solve
    reference_original=cls.reference
    control_original=cls.control
    marker_original=cls.marker
    osqp.OSQP.setup=setup;osqp.OSQP.update=update;osqp.OSQP.solve=solve

    def measured_core(self,state,ref,curvature,previous_steer,period=.025):
        global CONTEXT
        begin=time.perf_counter()
        record=dict(_begin=begin,matrix_build_ms=None,solver_setup_update_ms=None,solver_solve_wall_ms=None,
                    estimated_speed=float(state[2]),reference_speed=float(ref[0,2]),reference_end_speed=float(ref[-1,2]),
                    reference_curvature=float(curvature[0]),reference_max_curvature=float(np.max(np.abs(curvature))),
                    previous_steer=float(previous_steer))
        CONTEXT=record
        try:
            result=core_original(self,state,ref,curvature,previous_steer,period)
            controls,pred,status,iterations=result
            if controls is not None:
                record.update(solver_accel=float(controls[0,0]),raw_steering_command=float(controls[0,1]),
                              predicted_speed_dt=float(pred[1,2]),predicted_lateral_error_initial=float((state[:2]-ref[0,:2])@np.array([-np.sin(ref[0,3]),np.cos(ref[0,3])])),
                              model_dt=float(self.dt),model_speed_from_accel=float(state[2]+controls[0,0]*self.dt),
                              period_speed_from_accel=float(state[2]+controls[0,0]*period))
            return result
        finally:
            end=time.perf_counter();record['core_total_ms']=(end-begin)*1000
            if '_solve_end' in record:record['solution_decode_ms']=(end-record['_solve_end'])*1000
            record.pop('_begin',None);record.pop('_solve_end',None)
            self._recovery_profile=record;CONTEXT=None

    def measured_reference(self):
        begin=time.perf_counter()
        try:return reference_original(self)
        finally:self._reference_ms=(time.perf_counter()-begin)*1000

    def measured_marker(self,topic,*args,**kwargs):
        if headless and self.markers[topic].get_subscription_count()==0:return
        return marker_original(self,topic,*args,**kwargs)

    def measured_control(self):
        if not hasattr(self,'_recovery_pub'):
            self._recovery_pub=self.create_publisher(String,'/recovery/controller_diagnostics',100)
            self.pub=Capture(self.pub);self.diag=Capture(self.diag)
            self._recovery_last=None;self._recovery_emit_ms=0.
        begin=time.perf_counter();cpu=time.process_time();now=time.monotonic()
        gap=None if self._recovery_last is None else (now-self._recovery_last)*1000
        self._recovery_last=now;self._reference_ms=None;self.core._recovery_profile={}
        enabled=bool(self.get_parameter('enabled').value)
        control_original(self)
        total=(time.perf_counter()-begin)*1000;cpu_ms=(time.process_time()-cpu)*1000
        if self.state is None or self.diag.last is None:return
        old=json.loads(self.diag.last.data)
        if old['tick']!=self.tick:return
        record=dict(self.core._recovery_profile,tick=self.tick,enabled=enabled,status=old['status'],
                    observer_source_monotonic=now,variant=variant,headless_markers=headless,
                    full_callback_ms=total,callback_cpu_ms=cpu_ms,reference_ms=self._reference_ms,
                    computation_ms=old['computation_ms'],post_drive_tail_ms=max(0.,total-old['computation_ms']),
                    callback_interval_ms=gap,telemetry_previous_emit_ms=self._recovery_emit_ms,
                    pose_stamp=self.pose_stamp,ros_now_s=self.get_clock().now().nanoseconds*1e-9,
                    odom_receive_age_s=now-self.odom_time,waypoint_receive_age_s=now-self.wp_time,
                    state_x=float(self.state[0]),state_y=float(self.state[1]),state_yaw=float(self.state[3]),
                    estimated_speed=float(self.state[2]),steering_command=float(self.steer),
                    drive_speed=float(self.pub.last.drive.speed) if self.pub.last else None,
                    drive_stamp_s=(self.pub.last.header.stamp.sec+self.pub.last.header.stamp.nanosec*1e-9) if self.pub.last else None,
                    steer_limit=float(self.core.ms),nominal_period_s=float(self.period),
                    model_dt=float(self.core.dt),max_accel=float(self.core.ma))
        if self.wp is not None and len(self.wp):
            nearest=int(np.argmin(np.sum((self.wp[:,:2]-self.state[:2])**2,axis=1)))
            record['planner_nearest_speed']=float(self.wp[nearest,2])
        if record.get('predicted_speed_dt') is not None:
            record['drive_minus_predicted_speed']=record['drive_speed']-record['predicted_speed_dt']
        emit=time.perf_counter();self._recovery_pub.publish(String(data=json.dumps(record)))
        self._recovery_emit_ms=(time.perf_counter()-emit)*1000

    core_cls.solve=measured_core;cls.reference=measured_reference;cls.control=measured_control;cls.marker=measured_marker
    node_module.main()


if __name__=='__main__':main()
