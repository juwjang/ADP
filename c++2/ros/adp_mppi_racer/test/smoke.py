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
mode=sys.argv[1] if len(sys.argv)>1 else None
extra=[]
if mode:
 assert mode in ('off','y')
 extra=['--params-file',str(Path(__file__).resolve().parents[1]/'config'/f'phase2_{mode}.yaml')]
if os.environ.get('ADP_TIMING_PATH'):
 extra+=['-p','timing_path:='+os.environ['ADP_TIMING_PATH'],'-p','detail_log_path:='+os.environ['ADP_TIMING_PATH']+'.detail.csv','-p','report_enabled:=true']
process=subprocess.Popen(["ros2","run","adp_mppi_racer","mppi_racer_cpp","--ros-args",
 "-p","samples:=64","-p","horizon:=10","-p","raw_obstacles:=1",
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
  pose.publish(p);odom.publish(o);obs.publish(ObstacleArray());raw.publish(ObstacleArray())
 spin(1)
 assert process.poll() is None,"node failed at startup"
 assert not received,"published before required inputs"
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
 change=node.create_client(SetParameters,'/mppi_racer_cpp/set_parameters');assert change.wait_for_service(timeout_sec=5.)
 req=SetParameters.Request();req.parameters=[Parameter(name='dt',value=ParameterValue(type=3,double_value=.1))]
 future=change.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
 assert future.done() and not future.result().results[0].successful,'mutable dt accepted'
 req.parameters=[Parameter(name='horizon',value=ParameterValue(type=2,integer_value=11))]
 future=change.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=5.)
 assert future.done() and not future.result().results[0].successful,'mutable horizon accepted'
 wp.publish(waypoints(1.));spin(2,send)
 assert received and any(v>0 for _,v,_ in received),"no normal command"
 assert node.count_publishers("/drive")==1,"duplicate drive publishers"
 assert node.count_subscribers("/perception/detection/raw_obstacles")==1
 before=len(received);wp.publish(waypoints(2.));spin(1,send)
 assert len(received)>before and any(v>0 for _,v,_ in received[before:]),"update stopped control"
 spin(1,lambda:pose.publish(p))
 assert received[-1][1:]==(0.,0.),"stale odom did not stop"
 spin(.3,send)
 assert any(v>0 for _,v,_ in received[-5:]),"fresh inputs did not restore non-latched stale stop"
 spin(1,lambda:odom.publish(o))
 assert received[-1][1:]==(0.,0.),"stale pose did not stop"
 if os.environ.get('ADP_TEST_NONFINITE'):
  spin(.3,send)
  bad=Obstacle();bad.s_start=float('inf');bad.s_end=2.3;bad.d_right=-.15;bad.d_left=.15;bad.is_static=True
  boxes=ObstacleArray();boxes.obstacles=[bad]
  def invalid_raw():pose.publish(p);odom.publish(o);obs.publish(ObstacleArray());raw.publish(boxes)
  spin(.3,invalid_raw)
  assert process.poll() is None and any(v>0 for _,v,_ in received[-5:]),'raw rejection broke normal control'
  def invalid_tracked():pose.publish(p);odom.publish(o);obs.publish(boxes);raw.publish(ObstacleArray())
  spin(.3,invalid_tracked)
  assert received[-1][1:]==(0.,0.),'nonfinite tracked input did not stop'
  before=len(received);spin(1.,send)
  assert len(received)>before+20 and all(v==0. and steer==0. for _,v,steer in received[before:]),'fault failed to latch'
  print('PASS nonfinite raw rejection, tracked stop/latch',len(received)-before)
 print("PASS: actual topics, normal drive, one publisher, raw subscription, speed update, stale stop")
 print("drive messages",len(received))
finally:
 os.killpg(process.pid,signal.SIGINT)
 try:process.wait(timeout=10)
 except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=5)
 node.destroy_node();rclpy.shutdown()
