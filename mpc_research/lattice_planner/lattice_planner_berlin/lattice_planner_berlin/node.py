"""ROS2 adapter: sensors -> collision-checked WpntArray. Never publishes /drive."""
import collections
import dataclasses
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from f110_msgs.msg import Wpnt, WpntArray, ObstacleArray
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
from .core import Config, Reference, StaticMap, Lattice
from scipy.spatial import cKDTree


class Planner(Node):
    def __init__(self):
        super().__init__('lattice_planner')
        for field in dataclasses.fields(Config):
            value=getattr(Config(),field.name)
            self.declare_parameter(field.name,list(value) if isinstance(value,tuple) else value)
        for name,value in dict(rate_hz=15.,global_topic='/global_waypoints_scaled',sensor_timeout=.35,obstacle_memory_s=1.0,tracker_support_m=.05,laser_offset=.27,marker_hz=3.).items():
            self.declare_parameter(name,value)
        self.cfg=Config(**{f.name:self.get_parameter(f.name).value for f in dataclasses.fields(Config)})
        self.lattice=None;self.static=None;self.state=None;self.odom_stamp=0.;self.odom_received=0.;self.scan_received=0.;self.scans=collections.deque(maxlen=300);self.poses=collections.deque(maxlen=200);self.perception=[];self.perception_received=0.;self.tick=0;self.failures=0;self.marker_time=0.;self.last_status=None;self.raw_count=0;self.scan_frame='';self.registration={};self.registered_pose=None;self.boundary_points=np.empty((0,2));self.boundary_time=0.;self.yaw_rate=0.;self.scan_compute_ms=0.;self.last_plan_time=None
        self.pub=self.create_publisher(WpntArray,'/local_waypoints',10)
        self.diag=self.create_publisher(String,'/lattice/diagnostics',50)
        self.candidate_pub=self.create_publisher(MarkerArray,'/lattice/candidates',1)
        self.selected_pub=self.create_publisher(Marker,'/lattice/selected',1)
        self.obs_pub=self.create_publisher(Marker,'/lattice/sensed_points',1)
        self.create_subscription(WpntArray,self.get_parameter('global_topic').value,self.global_path,10)
        self.create_subscription(OccupancyGrid,'/map',self.map,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry,'/car_state/odom',self.odom,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_subscription(ObstacleArray,'/perception/obstacles',self.obstacles,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.reset,10)
        self.create_timer(1/self.get_parameter('rate_hz').value,self.plan)

    @staticmethod
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9

    def reset(self,_):
        self.scans.clear();self.poses.clear();self.perception=[];self.registered_pose=None;self.boundary_points=np.empty((0,2));self.boundary_time=0.
        if self.lattice:self.lattice.previous=None

    def global_path(self,m):
        if self.lattice is None and len(m.wpnts)>5:
            if m.header.frame_id not in ('','map'):raise ValueError('Global path must be in map frame')
            self.lattice=Lattice(Reference([[w.x_m,w.y_m,w.vx_mps,w.psi_rad,w.kappa_radpm,w.d_left,w.d_right] for w in m.wpnts]),self.cfg)

    def map(self,m):
        if m.header.frame_id not in ('','map'):raise ValueError('Map must be in map frame')
        q=m.info.origin.orientation;yaw=math.atan2(2*q.w*q.z,1-2*q.z*q.z)
        self.static=StaticMap(np.asarray(m.data).reshape(m.info.height,m.info.width)!=0,m.info.resolution,[m.info.origin.position.x,m.info.origin.position.y,yaw])

    def odom(self,m):
        if m.header.frame_id!='map':
            self.get_logger().error('Rejecting non-map vehicle pose');return
        p=m.pose.pose.position;q=m.pose.pose.orientation
        self.state=np.array([p.x,p.y,max(0.,m.twist.twist.linear.x),math.atan2(2*q.w*q.z,1-2*q.z*q.z)])
        self.yaw_rate=m.twist.twist.angular.z;self.odom_stamp=self.stamp(m);self.odom_received=time.monotonic();self.poses.append((self.odom_stamp,self.state.copy()))

    def scan(self,m):
        if self.state is None or self.static is None or not self.poses:return
        scan_start=time.perf_counter();stamp=self.stamp(m);now=time.monotonic()
        if now-self.scan_received<.045:return
        # Match PF pose by sensor timestamp, without the simulator's GT TF tree.
        times=np.array([p[0] for p in self.poses]);i=int(np.argmin(abs(times-stamp)))
        if abs(times[i]-stamp)>.2:return
        state=self.poses[i][1];ranges=np.asarray(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment
        valid=np.isfinite(ranges)&(ranges>max(m.range_min,.08))&(ranges<min(m.range_max,12.))
        a=angles[valid];r=ranges[valid];local=np.c_[r*np.cos(a)+self.get_parameter('laser_offset').value,r*np.sin(a)]
        if not len(local):return
        c,s=math.cos(state[3]),math.sin(state[3]);world=local@np.array([[c,s],[-s,c]])+state[:2]
        # Map fitting is used only to classify static wall returns. The obstacle
        # coordinates must remain in the same PF estimate as the MPC/vehicle pose;
        # moving only obstacles to a second localization estimate mixed frames.
        pf_world=world.copy()
        # Every actual return, including walls, constrains the footprint in the
        # same PF frame. Wall/object classification cannot remove a hard hazard.
        self.boundary_points=pf_world;self.boundary_time=now;self.scan_received=now
        prior=None
        if self.registered_pose is not None:
            previous_stamp,previous=self.registered_pose;dt=max(0.,min(.3,stamp-previous_stamp))
            predicted=previous.copy();predicted[:2]+=state[2]*dt*np.array([math.cos(previous[2]),math.sin(previous[2])]);predicted[2]+=self.yaw_rate*dt
            prior=np.r_[predicted[:2]-state[:2],math.atan2(math.sin(predicted[2]-state[3]),math.cos(predicted[2]-state[3]))]
        world,correction,residual,fraction=self.static.align(world,state[:2],prior)
        self.registration=dict(correction=correction.tolist(),wall_residual_m=residual,wall_inlier_fraction=fraction)
        # An unregistered cloud is not persisted as fictional obstacles. Its
        # absence still triggers the sensor timeout and the same MPC stop reference.
        if fraction<.55:
            self.scan_compute_ms=(time.perf_counter()-scan_start)*1000
            return
        self.registered_pose=(stamp,np.r_[state[:2]+correction[:2],state[3]+correction[2]])
        # Static walls are checked with the occupancy map. Retain non-map returns
        # from the full LiDAR FOV, including beside/behind the car while passing.
        points=pf_world[self.static.clearance(world)>.12]
        # Keep representative measured coordinates; voxel keys only remove duplicates.
        if len(points):points=points[np.unique(np.round(points/.04).astype(int),axis=0,return_index=True)[1]]
        self.scans.append((now,points));self.scan_received=now;self.scan_frame=m.header.frame_id;self.raw_count=len(points);self.scan_compute_ms=(time.perf_counter()-scan_start)*1000

    def obstacles(self,m):
        if self.lattice is None:return
        points=[]
        for ob in m.obstacles:
            ds=(ob.s_end-ob.s_start)%self.lattice.ref.total
            if ds>3 or abs(ob.d_left-ob.d_right)>3:continue
            ss=np.linspace(ob.s_start,ob.s_start+max(ds,.05),max(2,int(ds/.08)+1))
            dd=np.linspace(min(ob.d_left,ob.d_right),max(ob.d_left,ob.d_right),max(2,int(abs(ob.d_left-ob.d_right)/.08)+1))
            grid_s,grid_d=np.meshgrid(ss,dd);p,_,_,_,n,_,_=self.lattice.ref.frame(grid_s.ravel())
            points.extend(p+grid_d.ravel()[:,None]*n)
        self.perception=np.asarray(points).reshape(-1,2);self.perception_received=time.monotonic()

    def publish(self,path):
        out=WpntArray();out.header.frame_id='map';out.header.stamp=self.get_clock().now().to_msg()
        for i in range(len(path.xy)):
            w=Wpnt();w.id=i;w.x_m=float(path.xy[i,0]);w.y_m=float(path.xy[i,1]);w.s_m=float(path.arc[i]);w.d_m=float(path.d[i]);w.psi_rad=float(path.yaw[i]);w.kappa_radpm=float(path.curvature[i]);w.vx_mps=float(path.speed[i]);out.wpnts.append(w)
        self.pub.publish(out)

    def marker(self,points,color,idx=0,width=.025,kind=Marker.LINE_STRIP):
        m=Marker();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg();m.id=idx;m.ns='lattice';m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=width;m.scale.y=width;m.scale.z=width;m.color.r,m.color.g,m.color.b=color;m.color.a=.7;m.points=[Point(x=float(p[0]),y=float(p[1]),z=.14) for p in points];m.lifetime.sec=1
        return m

    def plan(self):
        start=time.perf_counter();now=time.monotonic();callback_gap=None if self.last_plan_time is None else (now-self.last_plan_time)*1000;self.last_plan_time=now
        if self.lattice is None or self.static is None or self.state is None:return
        while self.scans and now-self.scans[0][0]>self.get_parameter('obstacle_memory_s').value:self.scans.popleft()
        blocks=[p for _,p in self.scans if len(p)]
        raw_points=np.vstack(blocks) if blocks else np.empty((0,2))
        # A tracker box must be supported by sensor returns separated from the
        # static map. Stale TF/tracker wall ghosts otherwise blocked clear laps.
        if len(self.perception) and now-self.perception_received<.3 and len(raw_points):
            # A filled tracker box is an estimate, not an additional measured
            # surface. Limit its extension to one sensor voxel; a 30cm support
            # radius invented occupied space across valid narrow passages.
            supported=self.perception[cKDTree(raw_points).query(self.perception)[0]<self.get_parameter('tracker_support_m').value]
            if len(supported):blocks.append(supported)
        points=np.vstack(blocks) if blocks else np.empty((0,2))
        if len(points):points=points[np.unique(np.round(points/.05).astype(int),axis=0,return_index=True)[1]]
        stale=now-self.scan_received>self.get_parameter('sensor_timeout').value or now-self.odom_received>.3 or self.get_clock().now().nanoseconds/1e9-self.odom_stamp>.35
        current_curvature=self.yaw_rate/self.state[2] if self.state[2]>.3 else None
        boundaries=self.boundary_points if now-self.boundary_time<self.get_parameter('sensor_timeout').value else np.empty((0,2))
        if stale:
            self.lattice.boundary_tree=cKDTree(boundaries) if len(boundaries) else None
            tree=cKDTree(points) if len(points) else None
            path=self.lattice.stopping_reference(self.state,self.static,tree,current_curvature)
            candidates=[];status='stale_sensor'
        else:path,candidates,status=self.lattice.plan(self.state,self.static,points,current_curvature=current_curvature,boundary_points=boundaries)
        # The observed collision logs include large PF/map disagreement just
        # before a pass. Reduce speed only near a sensed object in that condition.
        delta=self.registration.get('correction',[0.,0.,0.]);pose_disagreement=math.hypot(delta[0],delta[1])>.25 or abs(delta[2])>.12
        nearby_obstacle=bool(len(points)) and float(np.min(np.linalg.norm(points-self.state[:2],axis=1)))<3.
        uncertainty_slowdown=status=='selected' and pose_disagreement and nearby_obstacle
        if uncertainty_slowdown:path.speed=np.minimum(path.speed,2.)
        self.failures+=int(status!='selected');self.tick+=1;self.publish(path)
        reasons=collections.Counter(p.reason or 'feasible' for p in candidates)
        elapsed=(time.perf_counter()-start)*1000
        diag=dict(tick=self.tick,status=status,compute_ms=elapsed,scan_compute_ms=self.scan_compute_ms,callback_interval_ms=callback_gap,failures=self.failures,candidates=len(candidates),rejections=dict(reasons),offset=path.offset,min_clearance_m=path.min_clearance if np.isfinite(path.min_clearance) else None,max_curvature=float(max(abs(path.curvature))),min_speed=float(min(path.speed)),reference_speed=float(path.speed[min(5,len(path.speed)-1)]),cost=path.cost if np.isfinite(path.cost) else None,components=path.components,sensor_points=len(points),boundary_points=len(boundaries),raw_points=self.raw_count,perception_points=len(self.perception),scan_age_s=now-self.scan_received,odom_age_s=now-self.odom_received,pose_stamp_age_s=self.get_clock().now().nanoseconds/1e9-self.odom_stamp,scan_frame=self.scan_frame,registration=self.registration,uncertainty_slowdown=uncertainty_slowdown)
        self.diag.publish(String(data=json.dumps(diag)))
        if status!=self.last_status:
            self.get_logger().info(json.dumps(diag));self.last_status=status
        if now-self.marker_time>1/self.get_parameter('marker_hz').value:
            self.marker_time=now
            # Display-only decimation avoids constructing tens of thousands of ROS
            # Point objects after a difficult replan. Collision/MPC samples stay dense.
            self.candidate_pub.publish(MarkerArray(markers=[self.marker(p.xy[np.unique(np.r_[np.arange(0,len(p.xy),4),len(p.xy)-1])],(1.,.15,.15) if p.reason else (.15,.55,1.),i) for i,p in enumerate(candidates)]))
            self.selected_pub.publish(self.marker(path.xy,(0.,1.,.2),width=.085));self.obs_pub.publish(self.marker(points,(1.,.6,0.),width=.055,kind=Marker.POINTS))


def main():
    rclpy.init();node=Planner()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()

if __name__=='__main__':main()
