"""Read-only ROS/default versus steady timer probe. Does not publish or alter clocks."""
import argparse,json,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=70);p.add_argument('--out',required=True);a=p.parse_args()
rclpy.init();n=Node('b_timing_probe');samples={'ros':[],'steady':[]};offsets=[];start=time.monotonic_ns()
def record(kind):samples[kind].append({'steady_ns':time.monotonic_ns(),'ros_ns':n.get_clock().now().nanoseconds})
n.create_timer(.02,lambda:record('ros'))
steady_clock=Clock(clock_type=ClockType.STEADY_TIME)
n.create_timer(.02,lambda:record('steady'),clock=steady_clock)
last=None
while (time.monotonic_ns()-start)/1e9<a.seconds:
 rclpy.spin_once(n,timeout_sec=.02)
 now=time.monotonic_ns();offset=n.get_clock().now().nanoseconds-now
 if last is not None and abs(offset-last)>20e6:offsets.append({'from_start_s':(now-start)/1e9,'delta_ms':(offset-last)/1e6})
 last=offset
out={'scope':'No sensors, no control; unmodified native ROS clock; timers in same executor','duration_s':a.seconds,'offset_steps':offsets,'timers':{}}
for k,v in samples.items():
 gaps=[{'from_start_s':(b['steady_ns']-start)/1e9,'gap_ms':(b['steady_ns']-x['steady_ns'])/1e6} for x,b in zip(v,v[1:])]
 out['timers'][k]={'n':len(v),'max_gap_ms':max((x['gap_ms'] for x in gaps),default=None),'gaps_over100ms':[x for x in gaps if x['gap_ms']>100]}
Path(a.out).write_text(json.dumps(out,indent=2)+'\n');n.destroy_node();rclpy.shutdown();print(json.dumps(out))