"""Small batched GetParameters request; avoids sequential full param dump under load."""
import json,sys
import rclpy
from rcl_interfaces.srv import GetParameters
names={
'mppi_racer':['samples','horizon','dt','seed','gap_close','bounds_margin','model_st_substeps','steer_lpf_alpha','speed_profile_mode','grp_merge','grp_ramp_k','grp_cl_w','grp_cl_thr','raw_obstacles','shield_stuck_escape'],
'ekf_filter_node':['imu0','imu0_config','odom0','odom0_config','frequency','use_sim_time','publish_tf'],
'speed_estimator':['pf_gain','pf_topic','drive_topic','output_topic','time_constant','speed_gain'],
'particle_filter':['odometry_topic','scan_topic','max_particles','range_method','rangelib_variant','motion_dispersion_x','motion_dispersion_y','motion_dispersion_theta'],
'detect':['tf_source','pf_frame','scan_frame','max_tf_age','pf_lead_s','laser_offset_x','odom_topic'],
'frenet_odom_republisher':['pose_source','pose_lead_s'],
'speed_scaler':['global_limit']}
fields={1:'bool_value',2:'integer_value',3:'double_value',4:'string_value',5:'byte_array_value',6:'bool_array_value',7:'integer_array_value',8:'double_array_value',9:'string_array_value'}
rclpy.init();n=rclpy.create_node('b_parameter_snapshot');result={}
try:
 for name in (sys.argv[1:] or list(names)):
  client=n.create_client(GetParameters,'/'+name+'/get_parameters')
  if not client.wait_for_service(timeout_sec=3):result[name]={'error':'service unavailable'};continue
  req=GetParameters.Request();req.names=names[name];f=client.call_async(req);rclpy.spin_until_future_complete(n,f,timeout_sec=5)
  if not f.done() or f.result() is None:result[name]={'error':'request timeout'};continue
  result[name]={key:(getattr(v,fields[v.type]) if v.type<5 else list(getattr(v,fields[v.type]))) if v.type in fields else None for key,v in zip(req.names,f.result().values)}
 print(json.dumps(result,indent=2))
finally:n.destroy_node();rclpy.shutdown()
