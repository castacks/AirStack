"""Two exact read-only parameter-service requests; no control/set clients."""
import json,os,time
assert os.environ.get('ROS_DOMAIN_ID')=='1' and os.environ.get('ROBOT_NAME')=='robot_1'
import rclpy
from rcl_interfaces.srv import GetParameters
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init(args=[])
n=rclpy.create_node('rrm_r31_readback_diagnosis',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
results=[];metadata=[]
try:
    start=time.monotonic()
    while time.monotonic()-start<1:rclpy.spin_once(n,timeout_sec=.025)
    queries=[('setpoint_raw','/robot_1/interface/mavros','/robot_1/interface/mavros/setpoint_raw/get_parameters',['thrust_scaling']),
             ('robot_interface','/robot_1/interface','/robot_1/interface/robot_interface/get_parameters',['actuation_startup_timeout_s','mavros_actuation_config'])]
    for name,namespace,service,names in queries:
        try:
            services=n.get_service_names_and_types_by_node(name,namespace)
            if len(services)>16:raise ValueError('SERVICE_METADATA_BOUND')
            selected=[dict(name=s,types=t) for s,t in services if s.endswith('/get_parameters')]
            metadata.append(dict(node=name,namespace=namespace,get_parameters=selected))
            if any(s['types']!=['rcl_interfaces/srv/GetParameters'] for s in selected):raise ValueError('SERVICE_TYPE_CONFLICT')
        except rclpy.node.NodeNameNonExistentError:
            metadata.append(dict(node=name,namespace=namespace,status='NODE_NOT_AVAILABLE_IN_SNAPSHOT'))
        client=n.create_client(GetParameters,service)
        row=dict(service=service,names=names,wait_started_wall_ns=time.time_ns(),wait_started_mono_ns=time.monotonic_ns(),availability_budget_s=.25,response_budget_s=.25)
        row['available']=client.wait_for_service(timeout_sec=.25)
        if row['available']:
            request=GetParameters.Request();request.names=names
            row.update(request_wall_ns=time.time_ns(),request_mono_ns=time.monotonic_ns())
            future=client.call_async(request)
            rclpy.spin_until_future_complete(n,future,timeout_sec=.25)
            row.update(finished_wall_ns=time.time_ns(),finished_mono_ns=time.monotonic_ns(),done=future.done())
            if future.done():
                response=future.result()
                if len(response.values)>2:raise ValueError('PARAMETER_RESPONSE_BOUND')
                row['response']=message_to_ordereddict(response)
            else:
                client.remove_pending_request(future);row['status']='RESPONSE_NOT_OBTAINED_WITHIN_250MS'
        else:row['status']='SERVICE_NOT_AVAILABLE_WITHIN_250MS'
        results.append(row);n.destroy_client(client)
    raw=json.dumps(dict(schema='rrm-r31-read-only-parameters/v1',metadata=metadata,requests=results,elapsed_s=time.monotonic()-start),allow_nan=False)
    if len(raw.encode())>32768:raise ValueError('RESULT_BOUND')
    print(raw,flush=True)
finally:n.destroy_node();rclpy.shutdown()
