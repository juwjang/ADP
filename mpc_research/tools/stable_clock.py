"""Experiment-only 1x ROS clock from CLOCK_MONOTONIC; never reads driving/GT data.

Scorer remains unchanged and still measures laps with time.monotonic(). This
prevents host wall-time corrections from entering sensor EKF integration times.
"""
import json,time
import rclpy
from rclpy.clock import Clock,ClockType
from rclpy.node import Node
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String
class StableClock(Node):
 def __init__(self):
  super().__init__('lattice_monotonic_clock');self.begin=time.monotonic_ns();self.epoch=time.time_ns();self.last_diag=0
  self.pub=self.create_publisher(ClockMessage,'/clock',10);self.diag=self.create_publisher(String,'/lattice/clock_diagnostics',10)
  self.declare_parameter('publish_hz',200.)
  hz=float(self.get_parameter('publish_hz').value)
  if not 100.<=hz<=1000.:raise ValueError('clock publication must be 100--1000 Hz')
  self.timer=self.create_timer(1./hz,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))
 def tick(self):
  elapsed=time.monotonic_ns()-self.begin;stamp=self.epoch+elapsed;message=ClockMessage();message.clock.sec,message.clock.nanosec=divmod(stamp,10**9);self.pub.publish(message)
  if elapsed-self.last_diag>10**9:
   self.last_diag=elapsed;self.diag.publish(String(data=json.dumps(dict(elapsed_s=elapsed/1e9,wall_minus_ros_s=(time.time_ns()-stamp)/1e9,rate_scale=1.,source='CLOCK_MONOTONIC'))))
def main():
 rclpy.init();node=StableClock()
 try:rclpy.spin(node)
 except KeyboardInterrupt:pass
 finally:node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
