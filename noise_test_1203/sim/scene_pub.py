import json,math,sys,rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,HistoryPolicy
from geometry_msgs.msg import Pose,PoseArray
from visualization_msgs.msg import Marker,MarkerArray
poses=json.loads(sys.argv[1]); SIZE=0.30
rclpy.init(); n=Node('scene_pub')
Q=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,history=HistoryPolicy.KEEP_LAST)
pub=n.create_publisher(PoseArray,'/sim/obstacles',Q)
mpub=n.create_publisher(MarkerArray,'/sim/obstacles/markers',Q)
def tick():
    stamp=n.get_clock().now().to_msg()
    m=PoseArray(); m.header.frame_id='map'; m.header.stamp=stamp
    arr=MarkerArray()
    for i,(x,y,th) in enumerate(poses.values()):
        p=Pose(); p.position.x=x; p.position.y=y; p.orientation.z=math.sin(th/2); p.orientation.w=math.cos(th/2); m.poses.append(p)
        b=Marker(); b.header.frame_id='map'; b.header.stamp=stamp; b.ns='sim_obstacles'; b.id=i; b.type=Marker.CUBE; b.action=Marker.ADD
        b.pose=p; b.pose.position.z=SIZE/2; b.scale.x=b.scale.y=b.scale.z=SIZE
        b.color.r,b.color.g,b.color.b,b.color.a=0.76,0.35,0.11,0.9; b.lifetime=Duration(sec=3); arr.markers.append(b)
        t=Marker(); t.header.frame_id='map'; t.header.stamp=stamp; t.ns='sim_obstacle_labels'; t.id=i; t.type=Marker.TEXT_VIEW_FACING; t.action=Marker.ADD
        t.pose.position.x=x; t.pose.position.y=y; t.pose.position.z=SIZE+0.25; t.pose.orientation.w=1.0; t.scale.z=0.28
        t.color.r,t.color.g,t.color.b,t.color.a=0.76,0.35,0.11,1.0; t.lifetime=Duration(sec=3); t.text=str(i+1); arr.markers.append(t)
    pub.publish(m); mpub.publish(arr)
n.create_timer(1.0,tick); tick()
try: rclpy.spin(n)
except KeyboardInterrupt: pass
