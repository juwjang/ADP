"""Real DDS pass-through/bias/seeded noise and unchanged serialized fields."""
import json,time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from noise_relay import make_node,NoiseModel
results=[]
for sigma,bias in [(0.,0.),(0.,.02),(.05,0.)]:
 rclpy.init(args=['--ros-args','-p','input_topic:=/test/in','-p','output_topic:=/test/out','-p',f'gaussian_std:={sigma}','-p',f'constant_bias:={bias}'])
 relay=make_node();n=Node('relay_probe');got=[]
 pub=n.create_publisher(Imu,'/test/in',50);sub=n.create_subscription(Imu,'/test/out',lambda m:got.append(m),50)
 ex=SingleThreadedExecutor();ex.add_node(n);ex.add_node(relay)
 end=time.monotonic()+10
 while time.monotonic()<end and (pub.get_subscription_count()<1 or relay.pub.get_subscription_count()<1):ex.spin_once(timeout_sec=.02)
 assert pub.get_subscription_count()==1 and relay.pub.get_subscription_count()==1
 model=NoiseModel(sigma,bias);expected=[]
 for i in range(200):
  m=Imu();m.header.stamp.sec=i+1;m.header.stamp.nanosec=7;m.header.frame_id='imu';m.orientation.w=1.;m.angular_velocity.x=.1;m.angular_velocity.y=.2;m.angular_velocity.z=.3;m.linear_acceleration.z=9.81;m.angular_velocity_covariance=[.01]*9
  expected.append(serialize_message(model.apply(m)));pub.publish(m)
  end=time.monotonic()+2
  while len(got)<i+1 and time.monotonic()<end:ex.spin_once(timeout_sec=.01)
 assert len(got)==200 and relay.received==relay.published==200
 assert [serialize_message(m) for m in got]==expected
 results.append(relay.finish());ex.shutdown();n.destroy_node();relay.destroy_node();rclpy.shutdown()
print(json.dumps(results,indent=2))
