"""Supervise one C++ controller in a separately prepared Berlin simulator domain."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from f110_msgs.msg import ObstacleArray, WpntArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Int32, String


def supervise(args):
    cfg=Path(__file__).with_name("configs")/(args.arm+".yaml")
    out=args.output.resolve()
    out.mkdir(exist_ok=False)
    domain=int(os.environ["ROS_DOMAIN_ID"])
    start=time.monotonic_ns
    process=None
    first_drive=None
    launch_time=None
    stop_time=None
    peak_rss=None
    seen={}
    waypoint_count=0
    lap=0
    reason="setup_error"
    last_health=0
    rclpy.init()
    node=rclpy.create_node("berlin_trial_recorder")
    binary=Path(subprocess.check_output(["ros2","pkg","prefix","adp_mppi_racer"],text=True).strip())/"lib/adp_mppi_racer/mppi_racer_cpp"
    command=[str(binary),"--ros-args","--params-file",str(cfg)]
    if args.profile:
        command+=["-p",f"profile_path:={out}/profile.csv","-p",f"log_path:={out}/trace.csv"]
    with (out/"events.csv").open("x") as events,(out/"controller.log").open("x") as log:
        writer=csv.writer(events)
        writer.writerow(("receive_monotonic_ns","event","value","other"))
        def event(key,value,other=""):
            seen[key]=start()
            writer.writerow((seen[key],key,value,other))
        def drive(msg):
            nonlocal first_drive
            event("drive",msg.drive.speed,msg.drive.steering_angle)
            if first_drive is None: first_drive=seen["drive"]
        def waypoints(msg):
            nonlocal waypoint_count
            waypoint_count=len(msg.wpnts)
            event("waypoints",waypoint_count)
        def lap_count(msg):
            nonlocal lap
            lap=msg.data
            event("lap",lap)
        node.create_subscription(AckermannDriveStamped,"/drive",drive,10)
        node.create_subscription(Int32,"/sim/lap_count",lap_count,10)
        node.create_subscription(String,"/sim/collision",lambda m:event("scorer_contact",m.data),10)
        node.create_subscription(PoseStamped,"/car_state/pose",lambda m:event("pose",m.pose.position.x,m.pose.position.y),10)
        node.create_subscription(Odometry,"/car_state/odom",lambda m:event("odom_speed",m.twist.twist.linear.x),10)
        node.create_subscription(WpntArray,"/global_waypoints_scaled",waypoints,10)
        for topic,key in (("/perception/detection/raw_obstacles","raw"),("/perception/obstacles","tracked")):
            node.create_subscription(ObstacleArray,topic,lambda m,k=key:event(k,len(m.obstacles)),10)
        try:
            until=time.monotonic()+15
            while time.monotonic()<until:
                rclpy.spin_once(node,timeout_sec=.05)
                fresh=all(start()-seen.get(k,0)<500_000_000 for k in ("pose","odom_speed"))
                if fresh and waypoint_count>0 and {"scorer","obstacle_spawner","detect","tracking"}<=set(node.get_node_names()):
                    break
            else: raise RuntimeError("base, PF, scaled waypoints, race manager or perception not ready")
            if node.count_publishers("/drive"): raise RuntimeError("existing /drive publisher")
            reason="node_start_error"
            launch_time=start()
            process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            while True:
                rclpy.spin_once(node,timeout_sec=.02)
                now=start()
                if now-last_health>=250_000_000:
                    last_health=now
                    if process.poll() is not None:
                        reason="node_exit" if first_drive else "node_start_error"
                        break
                    status_file=Path(f"/proc/{process.pid}/status")
                    try: status_lines=status_file.read_text().splitlines()
                    except FileNotFoundError: continue
                    for line in status_lines:
                        if line.startswith("VmHWM:"): peak_rss=int(line.split()[1])
                    if node.count_publishers("/drive")>1:
                        reason="multiple_drive_publishers";break
                if first_drive is None and now-launch_time>=10_000_000_000:
                    reason="no_first_drive";break
                if first_drive is not None and now-seen["drive"]>2_000_000_000:
                    reason="drive_stream_lost";break
                if lap>=args.laps:
                    reason="laps_done";break
                if now-launch_time>=args.seconds*1e9:
                    reason="time_limit";break
        except (Exception,KeyboardInterrupt) as error:
            if first_drive is not None: reason="recorder_error"
            if isinstance(error,KeyboardInterrupt): reason="interrupted"
            (out/"exception.txt").write_text(repr(error))
        finally:
            stop_time=start()
            if process and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try: process.wait(timeout=5)
                except subprocess.TimeoutExpired: process.kill();process.wait()
            result=dict(reason=reason,arm=args.arm,obstacles=args.obstacles,seed=args.seed,scale=args.scale,
                        pose_source="pf",domain=domain,command=command,profile=args.profile,
                        limit_laps=args.laps,limit_s=args.seconds,last_lap=lap,peak_rss_kib=peak_rss,
                        launch_ns=launch_time,first_drive_receive_ns=first_drive,stop_ns=stop_time,
                        seconds=(stop_time-launch_time)/1e9 if launch_time else None,
                        observed_drive_window_s=(stop_time-first_drive)/1e9 if first_drive else None)
            (out/"run.json").write_text(json.dumps(result,indent=2))
            node.destroy_node()
            if rclpy.ok():rclpy.shutdown()
    return reason not in ("time_limit","laps_done")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("arm",choices=("p1_base","p2_off","p2_y"))
    parser.add_argument("output",type=Path)
    parser.add_argument("--seed",required=True,type=int)
    parser.add_argument("--obstacles",required=True,type=int,choices=(1,3,5))
    parser.add_argument("--scale",required=True,type=float,choices=(.7,.8))
    parser.add_argument("--seconds",type=int,default=180,choices=range(1,181),metavar="1..180")
    parser.add_argument("--laps",type=int,default=10,choices=range(1,11),metavar="1..10")
    parser.add_argument("--profile",action="store_true")
    raise SystemExit(supervise(parser.parse_args()))
