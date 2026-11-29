import os,json,time
print(json.dumps({'diagnostic_environment':{k:os.environ.get(k) for k in ('ROS_DOMAIN_ID','ROS_DISTRO','ROBOT_NAME')}}),flush=True)
assert os.environ.get('ROS_DOMAIN_ID')=='1' and os.environ.get('ROS_DISTRO')=='jazzy' and os.environ.get('ROBOT_NAME')=='robot_1','TARGET'
import rclpy
rclpy.init(args=[])
n=rclpy.create_node('rrm_m02r15_truth_metadata',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
try:
 start=time.monotonic()
 while time.monotonic()-start<1:rclpy.spin_once(n,timeout_sec=.025)
 topics=n.get_topic_names_and_types()
 if len(topics)>256:raise ValueError('TOPIC_BOUND')
 nodes=n.get_node_names_and_namespaces()
 if len(nodes)>128:raise ValueError('NODE_BOUND')
 keys=['truth','ground','contact','state/pose','state/twist','local_position','odometry','/clock','/tf','mavros/state','extended_state']
 selected=[(t,k) for t,k in topics if any(x in t.lower() for x in keys)]
 if len(selected)>40:raise ValueError('CANDIDATE_BOUND')
 rows=[];count=0
 for t,k in selected:
  entries=n.get_publishers_info_by_topic(t);count+=len(entries)
  if len(entries)>8 or count>64:raise ValueError('ENDPOINT_BOUND')
  for ep in entries:
   gid=getattr(ep,'endpoint_gid',None)
   try:gid=bytes(gid).hex() if gid is not None else None
   except (TypeError,ValueError):gid=None
   rows.append(dict(topic=t,node_name=ep.node_name,node_namespace=ep.node_namespace,type=ep.topic_type,publisher_gid=gid))
 print(json.dumps(dict(wall_ns=time.time_ns(),steady_ns=time.monotonic_ns(),domain=1,scope='single finite ROS graph snapshot; no subscriptions, parameter or control requests; endpoint presence is not data freshness',topics=topics,nodes=nodes,selected_topics=selected,publisher_endpoints=rows)),flush=True)
finally:n.destroy_node();rclpy.shutdown()
