"""Bounded exact-topic F00 metadata; no graph enumeration or control clients.

An exact-topic/known-node API may allocate its scoped DDS response internally.
Pre-count publishers and reject oversized raced responses before serialization;
this does not assert an atomic DDS snapshot or a hard native-allocation limit.
"""
import json
import re
import time


def bounded_list(value, maximum, label):
    if not isinstance(value, (list, tuple)) or len(value) > maximum:
        raise ValueError(label)
    return value


def text(value, maximum=255):
    if not isinstance(value, str) or not value or len(value) > maximum or any(ord(c)<32 for c in value):
        raise ValueError('MALFORMED_OR_OVERSIZED_TEXT')
    return value


def absolute(value):
    text(value)
    if not re.fullmatch(r'/(?:[A-Za-z_][A-Za-z0-9_]*)(?:/[A-Za-z_][A-Za-z0-9_]*)*', value):
        raise ValueError('MALFORMED_ABSOLUTE_NAME')
    return value


def discover(node, topics, service_owners=(), missing_node_error=(), deadline=None):
    if not isinstance(topics, dict) or len(topics)>256:
        raise ValueError('TOPIC_BOUND')
    bounded_list(service_owners, 2, 'SERVICE_OWNER_BOUND')
    rows=[];total=0;services=[]
    def budget():
        if deadline is not None and time.monotonic()>=deadline:raise ValueError('DISCOVERY_DEADLINE')
    for topic,expected in topics.items():
        absolute(topic);text(expected);budget()
        count=node.count_publishers(topic)
        if type(count) is not int or not 0<=count<=8 or total+count>64:
            raise ValueError('ENDPOINT_COUNT_BOUND')
        endpoints=bounded_list(node.get_publishers_info_by_topic(topic),8,'ENDPOINT_BOUND')
        total+=len(endpoints)
        if total>64:raise ValueError('TOTAL_ENDPOINT_BOUND')
        entries=[];seen=set()
        for ep in endpoints:
            kind=text(ep.topic_type)
            if kind!=expected:raise ValueError('TOPIC_TYPE_CONFLICT:'+topic)
            name=text(ep.node_name);namespace=text(ep.node_namespace) if ep.node_namespace!='' else ''
            gid=getattr(ep,'endpoint_gid',None)
            if gid is None:
                identity=None;reason='NOT_SUPPLIED'
            else:
                bounded_list(gid,24,'GID_BOUND') if not isinstance(gid,(bytes,bytearray)) else None
                if len(gid) not in (16,24):raise ValueError('MALFORMED_GID')
                try:identity=bytes(gid).hex()
                except (ValueError,TypeError):raise ValueError('MALFORMED_GID')
                reason=None
            key=(name,namespace,identity)
            duplicate=key in seen;seen.add(key)
            entries.append(dict(node_name=name,node_namespace=namespace,type=kind,gid=identity,
                                gid_unavailable_reason=reason,duplicate_metadata=duplicate))
        rows.append(dict(topic=topic,expected_type=expected,publisher_count_before=count,
                         count_changed_during_query=count!=len(endpoints),
                         status='OBSERVED_ENDPOINTS' if entries else 'NOT_OBSERVED_IN_SNAPSHOT',publishers=entries))
    for name,namespace,required in service_owners:
        text(name);absolute(namespace);absolute(required[0]);text(required[1]);budget()
        try:found=node.get_service_names_and_types_by_node(name,namespace)
        except missing_node_error as exc:
            services.append(dict(node_name=name,node_namespace=namespace,service=required[0],
                                 status='NODE_NOT_AVAILABLE',exception_type=type(exc).__module__+'.'+type(exc).__qualname__,
                                 query='get_service_names_and_types_by_node',exception_message=str(exc)[:512]));continue
        bounded_list(found,32,'NODE_SERVICE_BOUND');matches=[]
        for row in found:
            bounded_list(row,2,'MALFORMED_SERVICE_ROW')
            if len(row)!=2:raise ValueError('MALFORMED_SERVICE_ROW')
            service,kinds=row;absolute(service);bounded_list(kinds,4,'SERVICE_TYPES_BOUND')
            for kind in kinds:text(kind)
            if service==required[0]:
                if kinds!=[required[1]]:raise ValueError('SERVICE_TYPE_CONFLICT')
                matches.append(dict(service=service,types=kinds))
        services.append(dict(node_name=name,node_namespace=namespace,service=required[0],
                             status='OBSERVED_SERVICE_METADATA' if matches else 'NOT_OBSERVED_IN_NODE_SNAPSHOT',matches=matches))
    result=dict(schema='rrm-targeted-discovery/v1',topics=rows,services=services,
                authority='UNVERIFIED',stationarity='UNVERIFIED',scope='Metadata only; no service requests or telemetry subscriptions')
    encoded=json.dumps(result,allow_nan=False,separators=(',',':'))
    if len(encoded.encode())>49152:raise ValueError('SERIALIZED_OUTPUT_BOUND')
    return result


def parse_result(raw):
    if not isinstance(raw,bytes) or len(raw)>65536:raise ValueError('OUTPUT_BOUND')
    depth=0;quoted=False;escaped=False
    for char in raw.decode('utf-8'):
        if quoted:
            if escaped:escaped=False
            elif char=='\\':escaped=True
            elif char=='"':quoted=False
        elif char=='"':quoted=True
        elif char in '[{':
            depth+=1
            if depth>16:raise ValueError('JSON_DEPTH_BOUND')
        elif char in ']}':depth-=1
    def unique(pairs):
        result={}
        for k,v in pairs:
            if k in result:raise ValueError('DUPLICATE_JSON_KEY')
            result[k]=v
        return result
    value=json.loads(raw,object_pairs_hook=unique)
    if not isinstance(value,dict) or value.get('schema')!='rrm-targeted-discovery/v1':raise ValueError('SCHEMA')
    bounded_list(value.get('topics'),256,'TOPIC_BOUND');bounded_list(value.get('services'),2,'SERVICE_OWNER_BOUND')
    return value

import os
if os.environ.get('ROS_DOMAIN_ID')!='1' or os.environ.get('ROBOT_NAME')!='robot_1' or os.environ.get('ROS_DISTRO')!='jazzy':raise ValueError('TARGET')
import rclpy
from rclpy.node import NodeNameNonExistentError
rclpy.init(args=[])
n=rclpy.create_node('rrm_m02r18_exact_discovery',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
try:
 start=time.monotonic()
 while time.monotonic()-start<1:rclpy.spin_once(n,timeout_sec=.025)
 result=discover(n,{'/robot_1/interface/mavros/state': 'mavros_msgs/msg/State', '/robot_1/interface/mavros/extended_state': 'mavros_msgs/msg/ExtendedState', '/robot_1/interface/mavros/local_position/odom': 'nav_msgs/msg/Odometry', '/robot_1/odometry_conversion/odometry': 'nav_msgs/msg/Odometry', '/robot_1/interface/actuation_ready': 'std_msgs/msg/Bool', '/robot_1/interface/actuation_status': 'std_msgs/msg/String', '/clock': 'rosgraph_msgs/msg/Clock', '/robot_1/tasks/takeoff/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/land/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/fixed_trajectory/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/navigate/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/exploration/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out': 'std_msgs/msg/Bool', '/robot_1/behavior/drone_safety_monitor/state_health_reason': 'std_msgs/msg/String', '/robot_1/behavior/drone_safety_monitor/pause_escalation_required': 'std_msgs/msg/Bool', '/robot_1/behavior/drone_safety_monitor/pause_intervention_status': 'std_msgs/msg/String', '/robot_1/sensors/ouster/point_cloud_raw': 'sensor_msgs/msg/PointCloud2', '/robot_1/sensors/front_stereo/left/image_rect': 'sensor_msgs/msg/Image', '/tf': 'tf2_msgs/msg/TFMessage', '/tf_static': 'tf2_msgs/msg/TFMessage'},[('robot_interface', '/robot_1/interface', ('/robot_1/interface/robot_command', 'airstack_msgs/srv/RobotCommand')), ('trajectory_control_node', '/robot_1/trajectory_controller', ('/robot_1/trajectory_controller/set_trajectory_mode', 'airstack_msgs/srv/TrajectoryMode'))],missing_node_error=NodeNameNonExistentError,deadline=start+5)
 result['wall_ns']=time.time_ns();result['steady_ns']=time.monotonic_ns()
 result['diagnostic_context']={k:os.environ.get(k) for k in ('ROS_DOMAIN_ID','ROBOT_NAME','ROS_DISTRO')}
 print(json.dumps(result,allow_nan=False,separators=(',',':')),flush=True)
finally:n.destroy_node();rclpy.shutdown()
