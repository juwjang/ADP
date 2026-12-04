"""Test-only yaw-rate relay. No covariance retuning and no control publications."""
import copy,json,math,random,time,signal
from pathlib import Path

class NoiseModel:
 def __init__(self,gaussian_std=0.,constant_bias=0.,noise_seed=1001,enabled=True):
  if not math.isfinite(gaussian_std) or gaussian_std<0:raise ValueError('gaussian_std')
  if not math.isfinite(constant_bias):raise ValueError('constant_bias')
  if type(noise_seed) is not int or not 0<=noise_seed<2**63:raise ValueError('noise_seed')
  if type(enabled) is not bool:raise ValueError('enabled')
  self.sigma=gaussian_std;self.bias=constant_bias;self.enabled=enabled;self.rng=random.Random(noise_seed)
 def apply(self,msg):
  out=copy.deepcopy(msg)
  if self.enabled and (self.sigma!=0 or self.bias!=0):
   noise=self.rng.gauss(0.,self.sigma) if self.sigma else 0.
   out.angular_velocity.z=float(msg.angular_velocity.z)+self.bias+noise
  return out

def make_node():
 import rclpy
 from rclpy.node import Node
 from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
 from rcl_interfaces.msg import SetParametersResult
 from sensor_msgs.msg import Imu
 class Relay(Node):
  def __init__(self):
   super().__init__('b_imu_noise_relay')
   defaults=dict(gaussian_std=0.,constant_bias=0.,noise_seed=1001,input_topic='/vesc/sensors/imu/raw',output_topic='/b_noise/imu',enabled=True,stats_path='')
   for k,v in defaults.items():self.declare_parameter(k,v)
   p={k:self.get_parameter(k).value for k in defaults};self.settings=p
   self.model=NoiseModel(p['gaussian_std'],p['constant_bias'],p['noise_seed'],p['enabled'])
   if not p['input_topic'] or not p['output_topic']:raise ValueError('empty topic')
   if self.resolve_topic_name(p['input_topic'])==self.resolve_topic_name(p['output_topic']):raise ValueError('relay loop')
   iq=QoSProfile(depth=50,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
   oq=QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.VOLATILE)
   self.pub=self.create_publisher(Imu,p['output_topic'],oq)
   self.sub=self.create_subscription(Imu,p['input_topic'],self.receive,iq)
   self.received=0;self.published=0;self.delays=[]
   self.add_on_set_parameters_callback(lambda ps:SetParametersResult(successful=False,reason='fixed trial settings; restart relay'))
  def receive(self,msg):
   start=time.perf_counter_ns();self.received+=1
   self.pub.publish(self.model.apply(msg));self.published+=1
   if len(self.delays)<100000:self.delays.append(time.perf_counter_ns()-start)
  def finish(self):
   vals=sorted(self.delays)
   result=dict(settings=self.settings,received=self.received,published=self.published,delay_samples=len(vals),delay_scope='local callback entry through publish return; not DDS end-to-end',delay_ms={k:(vals[min(len(vals)-1,math.ceil(q*len(vals))-1)]/1e6 if vals else None) for k,q in [('p50',.5),('p95',.95),('p99',.99),('max',1.)]})
   if self.settings['stats_path']:Path(self.settings['stats_path']).write_text(json.dumps(result,indent=2))
   return result
 return Relay()

def main():
 import rclpy
 rclpy.init();node=make_node()
 signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
 try:rclpy.spin(node)
 except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
 finally:
  node.finish();node.destroy_node()
  if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
