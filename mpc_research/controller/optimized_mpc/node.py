"""ROS2 interface for Berlin MPC; consumes the same PF/EKF state and local planner as PP."""
import json,math,time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from f110_msgs.msg import WpntArray
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point,PoseWithCovarianceStamped
from std_msgs.msg import Float64,String
from visualization_msgs.msg import Marker
from .core import BicycleMPC
from .speed_safety import obstacle_envelope
from sensor_msgs.msg import LaserScan

class MPCNode(Node):
    def __init__(self):
        super().__init__('mpc_controller')
        defaults=dict(rate_hz=40.,horizon=20,model_dt=.08,wheelbase=.3302,max_steer=.4189,max_steer_rate=3.2,max_accel=9.51,max_speed=20.,speed_scale=1.,q_xy=20.,q_speed=4.,q_yaw=10.,r_accel=.02,r_steer=.2,rd_steer=4.,max_lateral_accel=2.5,control_horizon=0,solver_eps=1e-4,solver_max_iter=3000,max_decel=0.,braking_preview=False,command_period=True,obstacle_braking=False,enabled=True)
        for k,v in defaults.items():self.declare_parameter(k,v)
        p=lambda k:self.get_parameter(k).value
        self.period=1/p('rate_hz');self.core=BicycleMPC(p('horizon'),p('model_dt'),p('wheelbase'),p('max_steer'),p('max_steer_rate'),p('max_accel'),p('max_speed'),p('q_xy'),p('q_speed'),p('q_yaw'),p('r_accel'),p('r_steer'),p('rd_steer'),p('max_lateral_accel'),p('control_horizon'),p('solver_eps'),p('solver_max_iter'),p('max_decel'))
        self.scan_points=None;self.scan_time=0.;self.stop_distance=None;self.state=None;self.wp=None;self.odom_time=0.;self.wp_time=0.;self.steer=0.;self.tick=0;self.failures=0;self.overruns=0;self.last_tick=None;self.resets=0
        self.pub=self.create_publisher(AckermannDriveStamped,'/drive',10);self.timing=self.create_publisher(Float64,'/controller/computation_ms',10);self.diag=self.create_publisher(String,'/mpc/diagnostics',10)
        self.markers={t:self.create_publisher(Marker,t,10) for t in ['/mpc/reference','/mpc/prediction','/mpc/vehicle','/mpc/trace']};self.trace=[]
        self.create_subscription(Odometry,'/car_state/odom',self.odom,qos_profile_sensor_data);self.create_subscription(WpntArray,'/local_waypoints',self.waypoints,10)
        self.create_subscription(PoseWithCovarianceStamped,'/initialpose',self.reset,10)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        self.create_timer(self.period,self.control)
        self.get_logger().info('MPC ready: PF pose/EKF twist via /car_state/odom; /local_waypoints -> /drive; no GT subscription')
    def reset(self,_):
        # A simulator reset also zeros its steering state. Do not carry a previous
        # command/warm start into a new pose. Coordinates are not used for control.
        self.state=None;self.steer=0.;self.core.previous=None;self.core.solver=None;self.resets+=1
    def scan(self,m):
        ranges=np.asarray(m.ranges);angles=m.angle_min+np.arange(len(ranges))*m.angle_increment;valid=np.isfinite(ranges)&(ranges>.08)&(ranges<min(m.range_max,12.))
        self.scan_points=np.c_[ranges[valid]*np.cos(angles[valid]),ranges[valid]*np.sin(angles[valid])][::2];self.scan_time=time.monotonic()
    def odom(self,m):
        p=m.pose.pose.position;q=m.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));self.state=np.array([p.x,p.y,np.clip(m.twist.twist.linear.x,0,20),yaw]);self.odom_time=time.monotonic();self.pose_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def waypoints(self,m):
        self.wp=np.array([[w.x_m,w.y_m,w.vx_mps,w.psi_rad,w.kappa_radpm] for w in m.wpnts]);self.wp_time=time.monotonic()
    def reference(self):
        w=self.wp;xy=w[:,:2];lengths=np.linalg.norm(np.diff(xy,axis=0),axis=1);arc=np.r_[0,np.cumsum(lengths)];vec=np.diff(xy,axis=0);u=np.clip(np.sum((self.state[:2]-xy[:-1])*vec,axis=1)/np.maximum(lengths**2,1e-12),0,1);proj=xy[:-1]+u[:,None]*vec;i=int(np.argmin(np.sum((proj-self.state[:2])**2,axis=1)));dist=arc[i]+u[i]*lengths[i]
        # Backward reachable speed envelope: v_i^2 <= v_{i+1}^2 + 2*b*ds.
        limits=np.minimum(np.maximum(w[:,2]*float(self.get_parameter('speed_scale').value),0),np.sqrt(self.core.lat/np.maximum(np.abs(w[:,4]),.001)))
        if self.get_parameter('obstacle_braking').value and self.scan_points is not None:
            yaw=self.state[3];c,s=math.cos(yaw),math.sin(yaw);rotation=np.array([[c,-s],[s,c]]);world=self.scan_points@rotation.T+self.state[:2]
            limits,self.stop_distance=obstacle_envelope(xy,arc,dist,world,limits,self.core.md)
        if self.get_parameter('braking_preview').value:
            for j in range(len(limits)-2,-1,-1):limits[j]=min(limits[j],math.sqrt(limits[j+1]**2+2*self.core.md*lengths[j]))
        headings=np.unwrap(w[:,3]);headings+=2*np.pi*round((self.state[3]-np.interp(dist,arc,headings))/(2*np.pi));ref=[];ks=[];speed=self.state[2];scale=float(self.get_parameter('speed_scale').value)
        for k in range(self.core.n+1):
            target=float(np.interp(dist,arc,limits)) if (self.get_parameter('braking_preview').value or self.get_parameter('obstacle_braking').value) else min(max(0,np.interp(dist,arc,w[:,2])*scale),math.sqrt(self.core.lat/max(abs(np.interp(dist,arc,w[:,4])),.001)));ref.append([np.interp(dist,arc,w[:,0]),np.interp(dist,arc,w[:,1]),target,np.interp(dist,arc,headings)]);ks.append(np.interp(dist,arc,w[:,4]));speed+=np.clip(target-speed,-self.core.ma*self.core.dt,self.core.ma*self.core.dt);dist=min(arc[-1],dist+max(.1,speed)*self.core.dt)
        return np.array(ref),ks
    def marker(self,topic,points,color,width=.07,kind=Marker.LINE_STRIP):
        m=Marker();m.header.frame_id='map';m.header.stamp=self.get_clock().now().to_msg();m.ns=topic;m.id=0;m.type=kind;m.action=Marker.ADD;m.pose.orientation.w=1.;m.scale.x=width;m.scale.y=width;m.scale.z=width;m.color.r,m.color.g,m.color.b=color;m.color.a=1.;m.points=[Point(x=float(p[0]),y=float(p[1]),z=.12) for p in points];self.markers[topic].publish(m)
    def control(self):
        if self.state is None or self.wp is None or len(self.wp)<3:
            # Never keep the last moving command when the planner withdraws its path.
            cmd=AckermannDriveStamped();cmd.header.stamp=self.get_clock().now().to_msg();cmd.drive.speed=0.;cmd.drive.steering_angle=0.;self.pub.publish(cmd);self.tick+=1
            self.diag.publish(String(data=json.dumps(dict(tick=self.tick,status='no_reference' if self.get_parameter('enabled').value else 'disabled',iterations=0,computation_ms=0.,solver_failures=self.failures,overruns=self.overruns))))
            return
        start=time.perf_counter();now=time.monotonic();gap=None if self.last_tick is None else (now-self.last_tick)*1000;self.last_tick=now;status='disabled';iters=0;speed=0.;pred=None;stale=now-self.odom_time>.5 or now-self.wp_time>.5 or (self.get_parameter('obstacle_braking').value and now-self.scan_time>.5)
        try:
            if self.get_parameter('enabled').value and not stale:
                ref,curv=self.reference();controls,pred,status,iters=self.core.solve(self.state,ref,curv,self.steer,self.period)
                if controls is None:self.failures+=1;self.steer=float(np.clip(self.steer,-self.core.ms,self.core.ms))
                else:
                    self.steer=float(np.clip(controls[0,1],max(-self.core.ms,self.steer-self.core.mr*self.period),min(self.core.ms,self.steer+self.core.mr*self.period)));speed=float(np.clip(self.state[2]+controls[0,0]*(self.period if self.get_parameter('command_period').value else self.core.dt),0,self.core.mv))
            elif stale:status='stale_input'
        except Exception as e:
            status='exception:'+str(e);self.failures+=1;self.get_logger().error(status)
        cmd=AckermannDriveStamped();cmd.header.stamp=self.get_clock().now().to_msg();cmd.header.frame_id='base_link';cmd.drive.speed=speed;cmd.drive.steering_angle=self.steer;self.pub.publish(cmd)
        # Include /drive publication in the measured loop, as in the PP instrumentation.
        ms=(time.perf_counter()-start)*1000;self.overruns+=int(ms>self.period*1000);self.tick+=1
        self.timing.publish(Float64(data=ms));self.diag.publish(String(data=json.dumps(dict(tick=self.tick,status=status,resets=self.resets,iterations=iters,computation_ms=ms,solver_failures=self.failures,overruns=self.overruns,callback_interval_ms=gap,pose_stamp=self.pose_stamp,odom_receive_age_s=now-self.odom_time,waypoint_receive_age_s=now-self.wp_time,obstacle_stop_distance_m=self.stop_distance,solver_ms=self.core.solver_ms,solver_update_ms=self.core.setup_ms,speed_command=speed,steering_command=self.steer))))
        if self.tick%8==0:
            if pred is not None:self.marker('/mpc/reference',ref[:,:2],(0.,.5,1.));self.marker('/mpc/prediction',pred[:,:2],(1.,.1,.1))
            x,y,v,heading=self.state;m=Marker();m.header.frame_id='map';m.type=Marker.ARROW;m.pose.position.x=float(x);m.pose.position.y=float(y);m.pose.orientation.z=math.sin(heading/2);m.pose.orientation.w=math.cos(heading/2);m.scale.x=.58;m.scale.y=.22;m.scale.z=.18;m.color.r=1.;m.color.g=.3;m.color.a=1.;self.markers['/mpc/vehicle'].publish(m)
            if not self.trace or np.linalg.norm(self.trace[-1]-self.state[:2])>.05:self.trace.append(self.state[:2].copy())
            self.trace=self.trace[-2000:];self.marker('/mpc/trace',self.trace,(0.,.65,.25),.035)

def main():
    rclpy.init();n=MPCNode()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:n.destroy_node();rclpy.try_shutdown()

if __name__ == "__main__":main()
