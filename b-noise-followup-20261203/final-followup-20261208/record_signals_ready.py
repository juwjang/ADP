"""Read-only diagnostic recorder; header and local receipt clocks kept separate."""
import csv,json,math,signal,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
class Recorder(Node):
 def __init__(self,out):
  super().__init__('b_noise_recorder');self.out=Path(out);self.file=(self.out/'signals.csv').open('w');self.w=csv.writer(self.file);self.w.writerow(['receipt_ns','stamp_ns','kind','x','y','yaw','v','wz','count','receipt_ros_ns','vy']);self.graph=[]
  for topic,kind in [('/car_state/pose_GT','gt_pose'),('/pf/viz/inferred_pose','pf'),('/car_state/pose','control_pose')]:self.create_subscription(PoseStamped,topic,lambda m,k=kind:self.pose(m,k),qos_profile_sensor_data)
  for topic,kind in [('/car_state/odom_GT','gt_odom'),('/estimated_speed/odom','model'),('/early_fusion/odom','ekf'),('/car_state/odom','control_odom')]:self.create_subscription(Odometry,topic,lambda m,k=kind:self.odom(m,k),qos_profile_sensor_data)
  for topic,kind in [('/vesc/sensors/imu/raw','imu'),('/b_noise/imu','noisy_imu')]:self.create_subscription(Imu,topic,lambda m,k=kind:self.row(m,k,wz=m.angular_velocity.z),qos_profile_sensor_data)
  self.create_subscription(AckermannDriveStamped,'/drive',lambda m:self.row(m,'drive',yaw=m.drive.steering_angle,v=m.drive.speed),200)
  for topic,kind in [('/perception/obstacles','tracked'),('/perception/detection/raw_obstacles','raw')]:self.create_subscription(ObstacleArray,topic,lambda m,k=kind:self.row(m,k,count=len(m.obstacles)),qos_profile_sensor_data)
  self.tf=(self.out/'tf.csv').open('w');self.tw=csv.writer(self.tf);self.tw.writerow(['stamp_ns','parent','child','x','y','yaw','receipt_ros_ns'])
  self.create_subscription(TFMessage,'/tf',self.transforms,qos_profile_sensor_data)
  self.create_subscription(LaserScan,'/scan',lambda m:self.row(m,'scan'),qos_profile_sensor_data)
  self.events=(self.out/'events.jsonl').open('w')
  self.create_subscription(String,'/sim/collision',self.event,qos_profile_sensor_data)
  self.create_timer(3.,self.snapshot)
  self.ready=False
  self.create_timer(.1,self.mark_ready)
 def mark_ready(self):
  if not self.ready:
   self.file.flush();self.tf.flush();self.snapshot()
   (self.out/'recorder_ready.json').write_text(json.dumps({'steady_ns':time.monotonic_ns(),'wall_ns':time.time_ns(),'executor_callback_ran':True,'drive_qos':'RELIABLE/volatile/depth200','note':'Future publisher discovery not guaranteed; trace coverage checked after every run'}))
   self.ready=True
 def event(self,m):
  self.events.write(json.dumps(dict(receipt_steady_ns=time.monotonic_ns(),receipt_ros_ns=self.get_clock().now().nanoseconds,topic='/sim/collision',data=m.data))+'\n');self.events.flush()
 def row(self,m,kind,x='',y='',yaw='',v='',wz='',count='',vy=''):
  self.w.writerow([time.monotonic_ns(),m.header.stamp.sec*10**9+m.header.stamp.nanosec,kind,x,y,yaw,v,wz,count,self.get_clock().now().nanoseconds,vy])
 def pose(self,m,kind):self.row(m,kind,x=m.pose.position.x,y=m.pose.position.y,yaw=yaw(m.pose.orientation))
 def odom(self,m,kind):self.row(m,kind,x=m.pose.pose.position.x,y=m.pose.pose.position.y,yaw=yaw(m.pose.pose.orientation),v=m.twist.twist.linear.x,wz=m.twist.twist.angular.z,vy=m.twist.twist.linear.y)
 def transforms(self,m):
  for t in m.transforms:self.tw.writerow([t.header.stamp.sec*10**9+t.header.stamp.nanosec,t.header.frame_id,t.child_frame_id,t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation),self.get_clock().now().nanoseconds])
 def snapshot(self):
  topics=['/drive','/vesc/sensors/imu/raw','/b_noise/imu','/estimated_speed/odom','/early_fusion/odom','/car_state/odom','/car_state/odom_GT','/car_state/pose_GT','/pf/viz/inferred_pose','/tf']
  def endpoints(items):return [dict(node=i.node_name,namespace=i.node_namespace,type=i.topic_type,reliability=str(i.qos_profile.reliability)) for i in items]
  self.graph.append(dict(receipt_ns=time.monotonic_ns(),topics={t:dict(publishers=endpoints(self.get_publishers_info_by_topic(t)),subscribers=endpoints(self.get_subscriptions_info_by_topic(t))) for t in topics}));self.file.flush();self.tf.flush()
 def finish(self):self.events.close();self.file.close();self.tf.close();(self.out/'graph.json').write_text(json.dumps(self.graph,indent=2))
rclpy.init();n=Recorder(sys.argv[1]);signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
try:rclpy.spin(n)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
finally:
 n.finish();n.destroy_node()
 if rclpy.ok():rclpy.shutdown()
