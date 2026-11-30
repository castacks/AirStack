import rclpy,time,json,os
rclpy.init(args=[]);n=rclpy.create_node('rrm_r48_truth_metadata',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
t=time.monotonic()
try:
 while time.monotonic()-t<2:rclpy.spin_once(n,timeout_sec=.05)
 topics=n.get_topic_names_and_types()
 if len(topics)>512:raise RuntimeError('TOPIC_METADATA_BOUND')
 candidates={name:types for name,types in topics if any(x in name.lower() for x in ('truth','physx','pegasus','ground','pose','odom','clock'))}
 out={'elapsed_s':time.monotonic()-t,'topic_count':len(topics),'candidates':candidates,'endpoints':{}}
 for topic in candidates:
  pubs=n.get_publishers_info_by_topic(topic)
  if len(pubs)>8:raise RuntimeError('ENDPOINT_BOUND')
  out['endpoints'][topic]=[{'node':p.node_name,'namespace':p.node_namespace,'type':p.topic_type,'gid':list(p.endpoint_gid)} for p in pubs]
 text=json.dumps(out)
 if len(text)>32768:raise RuntimeError('METADATA_OUTPUT_BOUND')
 print(text)
finally:n.destroy_node();rclpy.try_shutdown()
