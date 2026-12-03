"""Isolated ROS domain smoke; circular synthetic path, not Berlin driving."""
import math,os,signal,subprocess,time,sys
from pathlib import Path
from rcl_interfaces.srv import GetParameters,SetParameters
from rcl_interfaces.msg import Parameter,ParameterValue
import rclpy
from f110_msgs.msg import Wpnt,WpntArray,ObstacleArray,Obstacle
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped
prefix=os.environ.get("ADP_TEST_PREFIX","/tmp/adp-ros")
rclpy.init()
node=rclpy.create_node("adp_cpp_smoke")
received=[]
sub=node.create_subscription(AckermannDriveStamped,"/drive",lambda m:received.append((time.monotonic(),m.drive.speed,m.drive.steering_angle)),10)
wp=node.create_publisher(WpntArray,"/global_waypoints_scaled",10)
pose=node.create_publisher(PoseStamped,"/car_state/pose",10)
odom=node.create_publisher(Odometry,"/car_state/odom",10)
obs=node.create_publisher(ObstacleArray,"/perception/obstacles",10)
raw=node.create_publisher(ObstacleArray,"/perception/detection/raw_obstacles",10)
stage=int(sys.argv[1])
reset_test=len(sys.argv)>2
mode=None
extra=[]
if mode:
 assert mode in ('off','y')
 extra=['--params-file',str(Path(__file__).resolve().parents[1]/'config'/f'phase2_{mode}.yaml')]
process=subprocess.Popen(["ros2","run","adp_mppi_racer","mppi_racer_fault_test","--ros-args",
 "-p","samples:=64","-p","horizon:=10","-p",("raw_obstacles:=0" if reset_test else "raw_obstacles:=1"),"-p","grp_plan:=1","-p","pp_fraction:=0.25",
 "-p",f"test_fault_stage:={stage}","-p","shield_stuck_escape:=1","-p","shield_speed:=1.5","-p","unstick_s:=0.001",
 "-p","profile_path:="+prefix+"-callback.csv"]+extra,stdout=open(prefix+"-smoke-node.log","w"),stderr=subprocess.STDOUT,start_new_session=True)
try:
 def spin(duration,send=None):
  end=time.monotonic()+duration
  while time.monotonic()<end:
   if send:send()
   rclpy.spin_once(node,timeout_sec=.025)
 def waypoints(speed):
  m=WpntArray()
  for i in range(61):
   a=2*math.pi*(i%60)/60
   w=Wpnt();w.x_m=10*math.cos(a);w.y_m=10*math.sin(a);w.vx_mps=speed;w.d_left=2.;w.d_right=2.
   m.wpnts.append(w)
  return m
 p=PoseStamped();p.pose.position.x=10.;p.pose.orientation.z=math.sin(math.pi/4);p.pose.orientation.w=math.cos(math.pi/4)
 o=Odometry()
 def send():
  pose.publish(p);odom.publish(o);ob=Obstacle();ob.s_start=2.;ob.s_end=2.3;ob.d_right=-.15;ob.d_left=.15;ob.is_static=True;boxes=ObstacleArray();boxes.obstacles=[ob];obs.publish(boxes);raw.publish(ObstacleArray())
 spin(1)
 assert process.poll() is None,"node failed at startup"
 if mode:
  service=node.create_client(GetParameters,'/mppi_racer_cpp/get_parameters')
  assert service.wait_for_service(timeout_sec=5.)
  names=['grp_merge','grp_ramp_k','grp_pair_w','margin_squeeze','squeeze_floor_d','squeeze_slack']
  expected=[0,0,0.,0,.10,.04] if mode=='off' else [1,1,0.,1,.05,.04]
  req=GetParameters.Request();req.names=names;future=service.call_async(req)
  rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
  assert future.done()
  for name,value,expect in zip(names,future.result().values,expected):
   assert value.type==(2 if isinstance(expect,int) else 3),(name,'type')
   assert (value.integer_value if value.type==2 else value.double_value)==expect,(name,'value')
  print('PASS ROS parameters',mode,dict(zip(names,expected)))
 wp.publish(waypoints(1.));spin(2,send)
 assert received and received[-1][1:]==(0.,0.),"fault did not publish stop"
 service=node.create_client(GetParameters,'/mppi_racer_cpp/get_parameters');assert service.wait_for_service(timeout_sec=5.)
 def status():
  req=GetParameters.Request();req.names=['test_fault_calls','test_fault_hits','test_observer_target']
  future=service.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
  assert future.done();v=future.result().values
  return v[0].integer_value,v[1].integer_value,v[2].double_value
 first=status();assert first[1]==1 and first[2]==0.,first
 before=len(received);spin(1,send);second=status()
 assert first==second,(first,second)
 assert len(received)>before and all(v==0. and s==0. for _,v,s in received[before:])
 if reset_test:
  reset=node.create_client(SetParameters,'/mppi_racer_cpp/set_parameters');assert reset.wait_for_service(timeout_sec=5.)
  req=SetParameters.Request();req.parameters=[Parameter(name='test_reset',value=ParameterValue(type=1,bool_value=True))]
  future=reset.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
  assert future.done() and all(r.successful for r in future.result().results)
  before=len(received);spin(.8,send)
  assert any(v>0 for _,v,_ in received[before:]),'reset did not resume on a later callback'
  req=GetParameters.Request();req.names=['test_reset_result'];future=service.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
  assert future.result().values[0].bool_value
  print('PASS test-only ROS explicit reset and subsequent command')
 print('PASS actual ROS H3 stage' ,stage,'hits/calls/observer',first,'latched messages',len(received)-before)
finally:
 os.killpg(process.pid,signal.SIGINT)
 try:process.wait(timeout=10)
 except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
 node.destroy_node();rclpy.shutdown()
