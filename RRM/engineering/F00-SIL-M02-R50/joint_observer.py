import math
TOPICS={'/robot_1/interface/mavros/state': 'mavros_msgs/msg/State', '/robot_1/interface/mavros/extended_state': 'mavros_msgs/msg/ExtendedState', '/robot_1/interface/mavros/local_position/odom': 'nav_msgs/msg/Odometry', '/robot_1/odometry_conversion/odometry': 'nav_msgs/msg/Odometry', '/robot_1/interface/actuation_ready': 'std_msgs/msg/Bool', '/robot_1/interface/actuation_status': 'std_msgs/msg/String', '/clock': 'rosgraph_msgs/msg/Clock', '/robot_1/tasks/takeoff/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/land/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/fixed_trajectory/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/navigate/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/tasks/exploration/_action/status': 'action_msgs/msg/GoalStatusArray', '/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out': 'std_msgs/msg/Bool', '/robot_1/behavior/drone_safety_monitor/state_health_reason': 'std_msgs/msg/String', '/robot_1/behavior/drone_safety_monitor/pause_escalation_required': 'std_msgs/msg/Bool', '/robot_1/behavior/drone_safety_monitor/pause_intervention_status': 'std_msgs/msg/String'}
def callback_metadata(info):
    """Retain optional diagnostic metadata without guessing publisher identity.

    Jazzy7.1.13 supplies a timestamp/sequence dictionary without publisher_gid.
    Unknown or malformed optional fields are explicitly unavailable; payload and
    safety validation remain independent and must still fail on their errors.
    """
    def field(name):
        return info.get(name) if isinstance(info, dict) else getattr(info, name, None)

    gid = field('publisher_gid')
    gid_hex = None
    reason = None
    if gid is None:
        reason = 'missing_or_null'
    elif not isinstance(gid, (bytes, bytearray, memoryview, list, tuple)):
        reason = 'malformed'
    else:
        try:
            if len(gid) == 0:
                reason = 'empty'
            elif len(gid) > 64 or (isinstance(gid, (list, tuple)) and
                    any(type(v) is not int or not 0 <= v <= 255 for v in gid)):
                reason = 'malformed'
            else:
                raw_gid = bytes(gid)
                if not 0 < len(raw_gid) <= 64:
                    reason = 'malformed'
                elif not any(raw_gid):
                    reason = 'all_zero'
                else:
                    gid_hex = raw_gid.hex()
        except (ValueError, TypeError):
            reason = 'malformed'
    result = {'publisher_gid_hex': gid_hex,
              'publisher_gid_status': 'AVAILABLE' if gid_hex is not None else 'UNAVAILABLE',
              'publisher_gid_reason': reason, 'metadata_unavailable': [], 'metadata_issues': {}}
    if reason is not None:
        result['metadata_unavailable'].append('publisher_gid')
        result['metadata_issues']['publisher_gid'] = reason
    for field_name, output_name in (('source_timestamp', 'middleware_source_ns'),
                                    ('received_timestamp', 'middleware_received_ns')):
        value = field(field_name)
        issue = None
        if value is None:
            issue = 'missing_or_null'
        elif type(value) is not int or not -(2**63) <= value < 2**63:
            value = None
            issue = 'malformed'
        result[output_name] = value
        if issue is not None:
            result['metadata_unavailable'].append(field_name)
            result['metadata_issues'][field_name] = issue
    return result

def unsafe(topic, data, initial):
    if topic.endswith('/mavros/state') and (data['armed'] or not data['connected']):
        return 'ARMED_OR_DISCONNECTED'
    if topic.endswith('/extended_state') and data['landed_state'] != 1:
        return 'NOT_ON_GROUND'
    if topic.endswith('/state_estimate_timed_out') or topic.endswith('/pause_escalation_required'):
        if data['data']:
            return 'SAFETY_FAULT_INDICATOR'
    if topic.endswith('/_action/status') and any(s['status'] in (1, 2, 3) for s in data['status_list']):
        return 'ACTIVE_OR_PENDING_GOAL'
    if topic.endswith('/odometry') or topic.endswith('/local_position/odom'):
        xyz = data['pose']['pose']['position']
        velocity = data['twist']['twist']['linear']
        if not all(math.isfinite(v) for v in (*xyz.values(), *velocity.values())):
            return 'NONFINITE_ODOMETRY'
        initial.setdefault(topic, xyz)
        if xyz != initial[topic] or any(v != 0 for v in velocity.values()):
            return 'MOTION_UNRESOLVED'
    return None
"""R38 bounded passive state observer; existing R20 validators, no services."""
import json,os,time,signal
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict
# Existing R20 TOPICS/unsafe/callback_metadata are prepended, unchanged.
assert os.environ.get('ROS_DOMAIN_ID')=='1' and os.environ.get('ROBOT_NAME')=='robot_1'
bindings={t:k for t,k in TOPICS.items() if k!='nav_msgs/msg/Odometry' and t!='/clock'}
stop=False
def halt(*args):
 global stop
 stop=True
signal.signal(signal.SIGINT,halt);signal.signal(signal.SIGTERM,halt)
rclpy.init(args=[]);n=rclpy.create_node('rrm_r50_joint_diagnosis',enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
start=time.monotonic();count=0;total_bytes=0;initial={};subs=[];setup_started_ns=time.monotonic_ns()
def output(row):
 global total_bytes
 text=json.dumps(row,allow_nan=False);total_bytes+=len(text.encode())+1
 if total_bytes>2*1024*1024:raise RuntimeError('WATCH_OUTPUT_BOUND')
 print(text,flush=True)
def callback(topic,kind):
 def receive(message,info):
  global count,stop
  data=message_to_ordereddict(message);reason=unsafe(topic,data,initial)
  if kind=='std_msgs/msg/Bool' and type(data.get('data')) is not bool:reason='INVALID_BOOL'
  if kind=='std_msgs/msg/String' and not isinstance(data.get('data'),str):reason='INVALID_STRING'
  if topic.endswith('/state_health_reason') and data['data']!='healthy':reason='MONITOR_NOT_HEALTHY'
  if topic.endswith('/pause_intervention_status'):
   state=json.loads(data['data'])
   if any(state.get(k) for k in ('active','escalation_required','deadline_exceeded')):reason='MONITOR_INTERVENTION_ACTIVE'
  count+=1
  if count>4096:raise RuntimeError('WATCH_CALLBACK_BOUND')
  output(dict(kind='sample',topic=topic,type=kind,message=data,receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),metadata=callback_metadata(info),critical=reason))
  if reason:stop=True
 return receive
try:
 for topic,kind in bindings.items():
  qos=qos_profile_sensor_data
  if kind=='action_msgs/msg/GoalStatusArray':qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  begin=time.monotonic_ns()
  subs.append(n.create_subscription(get_message(kind),topic,callback(topic,kind),qos))
  output(dict(kind='subscription_created',topic=topic,begin_monotonic_ns=begin,end_monotonic_ns=time.monotonic_ns(),requested_reliability=str(qos.reliability),requested_durability=str(qos.durability)))
 setup_finished_ns=time.monotonic_ns();start=time.monotonic()
 output(dict(kind='setup_complete',setup_started_ns=setup_started_ns,setup_finished_ns=setup_finished_ns))
 output(dict(kind='observer_started',pid=os.getpid(),wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),topics=bindings,bound_s=8,record_bound=4096,output_bound=2097152))
 # Targeted endpoint metadata only; no graph-wide discovery.
 metadata_schedule=[0.0,2.0,6.0];metadata_index=0;next_metadata=start
 while not stop and time.monotonic()-start<8:
  rclpy.spin_once(n,timeout_sec=.01)
  if next_metadata is not None and time.monotonic()>=next_metadata:
   rows={}
   for topic in bindings:
    pubs=n.get_publishers_info_by_topic(topic)
    if len(pubs)>8:raise RuntimeError('PUBLISHER_METADATA_BOUND')
    rows[topic]=[dict(node=p.node_name,namespace=p.node_namespace,type=p.topic_type,gid=list(p.endpoint_gid),offered_reliability=str(p.qos_profile.reliability),offered_durability=str(p.qos_profile.durability)) for p in pubs]
   output(dict(kind='endpoints',wall_ns=time.time_ns(),monotonic_ns=time.monotonic_ns(),publishers=rows));metadata_index+=1;next_metadata=start+metadata_schedule[metadata_index] if metadata_index<len(metadata_schedule) else None
 output(dict(kind='observer_finished',count=count,elapsed_s=time.monotonic()-start,requested_stop=stop))
except BaseException as error:
 output(dict(kind='observer_error',critical=repr(error)));raise
finally:
 n.destroy_node();rclpy.try_shutdown()

