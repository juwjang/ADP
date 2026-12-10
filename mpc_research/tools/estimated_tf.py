"""PF laser pose -> isolated TF stream for perception. Never reads simulator TF."""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped,TransformStamped
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

class EstimatedTF(Node):
 def __init__(self):
  super().__init__('estimated_sensor_tf');self.frame=None;self.pub=self.create_publisher(TFMessage,'/optimization/tf_estimated',50);self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data);self.create_subscription(PoseStamped,'/pf/viz/inferred_pose',self.pose,qos_profile_sensor_data)
 def scan(self,m):self.frame=m.header.frame_id
 def pose(self,m):
  if self.frame is None:return
  t=TransformStamped();t.header=m.header;t.header.frame_id='map';t.child_frame_id=self.frame.rsplit('/',1)[0]+'/base_link';q=m.pose.orientation;yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z);t.transform.translation.x=m.pose.position.x;t.transform.translation.y=m.pose.position.y;t.transform.rotation=m.pose.orientation;self.pub.publish(TFMessage(transforms=[t]))
def main():
 rclpy.init();n=EstimatedTF()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
