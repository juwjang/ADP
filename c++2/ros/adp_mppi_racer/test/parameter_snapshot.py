"""Read actual startup parameters from the final binary in an isolated domain."""
import json,signal,subprocess,sys
import rclpy
from rcl_interfaces.srv import ListParameters,GetParameters
rclpy.init();node=rclpy.create_node('acceptance_parameters')
exe='/tmp/adp-acceptance-ros-install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp'
p=subprocess.Popen([exe,'--ros-args','--params-file','/tmp/adp-load-y.yaml','-p','report_enabled:=true','-p','timing_path:=/tmp/adp-parameter-timing.csv','-p','detail_log_path:=/tmp/adp-parameter-detail.csv','-p','profile_path:=/tmp/adp-ros-callback.csv'],stdout=open('/tmp/adp-parameter-node.log','w'),stderr=subprocess.STDOUT)
try:
 listing=node.create_client(ListParameters,'/mppi_racer_cpp/list_parameters');assert listing.wait_for_service(timeout_sec=10.)
 future=listing.call_async(ListParameters.Request());rclpy.spin_until_future_complete(node,future,timeout_sec=10.);assert future.done();names=sorted(future.result().result.names)
 client=node.create_client(GetParameters,'/mppi_racer_cpp/get_parameters');assert client.wait_for_service(timeout_sec=5.)
 request=GetParameters.Request();request.names=names;future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=10.)
 result={}
 for name,value in zip(names,future.result().values):
  field={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value'}.get(value.type)
  assert field,(name,value.type);result[name]=dict(type=value.type,value=getattr(value,field))
 for key,expected in dict(samples=1024,horizon=30,control_rate=40.,grp_merge=1,grp_ramp_k=1,grp_pair_w=0.,margin_squeeze=1,grp_cl_w=50.).items():assert result[key]['value']==expected
 open(sys.argv[1],'w').write(json.dumps(result,indent=2,sort_keys=True));print('PASS actual parameter snapshot',len(result))
finally:
 p.send_signal(signal.SIGINT);p.wait(timeout=10.);node.destroy_node();rclpy.shutdown()
