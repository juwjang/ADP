"""Query an isolated candidate with no waypoint, pose or odometry publishers."""
import argparse
import json
import os
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from rcl_interfaces.srv import GetParameters, ListParameters


def call(node, srv, suffix, req):
    client=node.create_client(srv,"/mppi_racer_cpp/"+suffix)
    if not client.wait_for_service(timeout_sec=10.):
        raise RuntimeError("service unavailable: "+suffix)
    future=client.call_async(req)
    rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
    if not future.done(): raise TimeoutError(suffix)
    return future.result()


def inspect(exe, config, output):
    rclpy.init()
    node=rclpy.create_node("adp_step5_parameter_inspection")
    cmd=[str(exe)]
    if config: cmd+=["--ros-args","--params-file",str(config)]
    process=None
    try:
        for topic in ("/drive","/global_waypoints_scaled","/car_state/pose","/car_state/odom"):
            if node.count_publishers(topic): raise RuntimeError("domain in use: "+topic)
        with output.with_suffix(".log").open("x") as log:
            process=subprocess.Popen(cmd,stdout=log,stderr=log)
            keys=sorted(call(node,ListParameters,"list_parameters",ListParameters.Request()).result.names)
            req=GetParameters.Request(); req.names=keys
            vals=call(node,GetParameters,"get_parameters",req).values
            assert len(keys)==len(vals)
            values={}
            for k,v in zip(keys,vals):
                types={1:("bool",v.bool_value),2:("integer",v.integer_value),3:("double",v.double_value),4:("string",v.string_value)}
                kind,value=types[v.type]
                values[k]={"type":kind,"value":value}
            if config:
                for k,v in yaml.safe_load(config.read_text())["mppi_racer_cpp"]["ros__parameters"].items():
                    assert values[k]["value"]==v and type(values[k]["value"]) is type(v),(k,v,values[k])
            assert process.poll() is None
            with output.open("x") as f: json.dump(values,f,indent=2)
    finally:
        if process and process.poll() is None:
            process.terminate()
            try: process.wait(timeout=5)
            except subprocess.TimeoutExpired: process.kill(); process.wait()
        node.destroy_node();rclpy.shutdown()


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("exe",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--config",type=Path);a=p.parse_args();inspect(a.exe,a.config,a.output)
