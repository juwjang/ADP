"""LiDAR-only point-to-plane incremental odometry; no map, GT or commands."""
import json,math,time
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String

class ScanOdometry(Node):
 def __init__(self):
  super().__init__('scan_odometry');self.previous=None;self.stamp=None;self.velocity=np.zeros(3);self.pub=self.create_publisher(Odometry,'/optimization/scan_odom',10);self.diag=self.create_publisher(String,'/optimization/scan_odom_diagnostics',10);self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data);self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.reset,10)
 def reset(self,_):self.previous=None;self.stamp=None;self.velocity[:]=0
 def scan(self,m):
  stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if self.stamp is not None and stamp-self.stamp<.055:return
  start=time.perf_counter();ranges=np.array(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment;valid=np.isfinite(ranges)&(ranges>.12)&(ranges<min(m.range_max,12.));points=np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid])][::3]
  if len(points)<40:return
  residual=0.;condition=0.;accepted=True
  if self.previous is not None:
   dt=stamp-self.stamp
   if dt<=0 or dt>.4:self.previous=None;return
   prev=self.previous;tree=cKDTree(prev);tangent=np.roll(prev,-1,axis=0)-np.roll(prev,1,axis=0);normal=np.c_[-tangent[:,1],tangent[:,0]];normal/=np.maximum(np.linalg.norm(normal,axis=1)[:,None],1e-9)
   delta=self.velocity*dt
   for iteration in range(12):
    c,s=math.cos(delta[2]),math.sin(delta[2]);rot=np.array([[c,-s],[s,c]]);trans=points@rot.T+delta[:2];distance,idx=tree.query(trans);norm=normal[idx];err=np.sum(norm*(trans-prev[idx]),axis=1);mask=(distance<.5)&(np.abs(err)<.2)&(np.linalg.norm(tangent[idx],axis=1)<.7)
    if mask.sum()<30:accepted=False;break
    rotated=points@rot.T;J=np.c_[norm[:,0],norm[:,1],-norm[:,0]*rotated[:,1]+norm[:,1]*rotated[:,0]][mask];b=err[mask];weight=np.minimum(1.,.04/np.maximum(abs(b),1e-9));H=J.T@(weight[:,None]*J);condition=float(np.linalg.cond(H));step=np.linalg.solve(H+np.eye(3)*1e-6,-J.T@(weight*b));delta+=step
    residual=float(np.sqrt(np.mean(b*b)))
    if np.linalg.norm(step)<1e-5:break
   raw=delta/dt
   if abs(raw[0])>12 or abs(raw[1])>5 or abs(raw[2])>12 or condition>1e6 or residual>.15:accepted=False
   if accepted:self.velocity=.65*raw+.35*self.velocity
   else:self.velocity*=.8
  self.previous=points;self.stamp=stamp
  out=Odometry();out.header.stamp=m.header.stamp;out.header.frame_id='odom';out.child_frame_id='car_state/base_link';out.pose.pose.orientation.w=1.;out.twist.twist.linear.x=float(self.velocity[0]);out.twist.twist.linear.y=float(self.velocity[1]-.27*self.velocity[2]);out.twist.twist.angular.z=float(self.velocity[2]);out.twist.covariance[0]=.04 if accepted else 1.;out.twist.covariance[7]=.09;out.twist.covariance[35]=.04;self.pub.publish(out);self.diag.publish(String(data=json.dumps(dict(accepted=accepted,residual=residual,condition=condition,compute_ms=(time.perf_counter()-start)*1000,velocity=self.velocity.tolist()))))

def main():
 rclpy.init();n=ScanOdometry()
 try:rclpy.spin(n)
 except KeyboardInterrupt:pass
 finally:n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
