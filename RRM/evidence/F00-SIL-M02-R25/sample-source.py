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
"""R20 sampled preflight. Inject original TOPICS, unsafe, callback_metadata.

Two distinct scopes: safety/task state first, affected odometry second. Neither
is a complete SIL run or a waiver of independent stationarity. Every received
message is safety-checked; only first/latest per channel retained with counts.
"""
import json
import os
import time


def sample(mode):
    if mode not in ('safety','odometry'):
        raise ValueError('SCOPE')
    if os.environ.get('ROS_DOMAIN_ID')!='1' or os.environ.get('ROBOT_NAME')!='robot_1':
        raise ValueError('TARGET')
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,LivelinessPolicy,qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    odom={t:k for t,k in TOPICS.items() if k=='nav_msgs/msg/Odometry'}
    bindings=odom if mode=='odometry' else {t:k for t,k in TOPICS.items() if t not in odom and t!='/clock'}
    if len(bindings)>16:raise ValueError('CHANNEL_BOUND')
    rclpy.init(args=[])
    node=rclpy.create_node('rrm_m02r20_'+mode,enable_rosout=False,start_parameter_services=False,use_global_arguments=False)
    start=time.monotonic();stops=[];counts={};first={};last={};initial={};subscriptions=[]
    def snapshot():
        return dict(schema='rrm-safety-sample/v1',mode=mode,counts=dict(counts),first=dict(first),last=dict(last),
                    missing_topics=sorted(set(bindings)-set(counts)),stop_reasons=list(stops),
                    elapsed_s=time.monotonic()-start,retention='First/latest per channel; every received message checked; not lossless',
                    stationarity='UNVERIFIED',authority='UNVERIFIED',full_sil_admitted=False)
    def receiver(topic,kind):
        def receive(msg,info):
            data=message_to_ordereddict(msg)
            if kind=='std_msgs/msg/Bool' and type(data.get('data')) is not bool:raise ValueError('MALFORMED_BOOL')
            if kind=='std_msgs/msg/String' and not isinstance(data.get('data'),str):raise ValueError('MALFORMED_STRING')
            if kind=='mavros_msgs/msg/State' and any(type(data.get(k)) is not bool for k in ('connected','armed')):raise ValueError('MALFORMED_STATE')
            if kind=='mavros_msgs/msg/ExtendedState' and (type(data.get('landed_state')) is not int or not 0<=data['landed_state']<=4):raise ValueError('MALFORMED_LANDED')
            if kind=='action_msgs/msg/GoalStatusArray':
                status=data.get('status_list')
                if not isinstance(status,list) or len(status)>32:raise ValueError('TASK_STATUS_BOUND')
                if any(not isinstance(s,dict) or type(s.get('status')) is not int or not 0<=s['status']<=6 for s in status):raise ValueError('MALFORMED_TASK_STATUS')
            record=dict(topic=topic,type=kind,message=data,receipt_wall_ns=time.time_ns(),
                        receipt_monotonic_ns=time.monotonic_ns(),metadata=callback_metadata(info))
            if len(json.dumps(record,allow_nan=False).encode())>4096:raise ValueError('MESSAGE_OUTPUT_BOUND')
            reason=unsafe(topic,data,initial)
            if reason:stops.append(reason)
            if sum(counts.values())>=4096:raise ValueError('CALLBACK_COUNT_BOUND')
            counts[topic]=counts.get(topic,0)+1
            first.setdefault(topic,record);last[topic]=record
            if len(json.dumps(snapshot(),allow_nan=False).encode())>49152:raise ValueError('RESULT_OUTPUT_BOUND')
        return receive
    try:
        for t,k in bindings.items():
            qos=qos_profile_sensor_data
            if k=='action_msgs/msg/GoalStatusArray':
                qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL,liveliness=LivelinessPolicy.AUTOMATIC)
            subscriptions.append(node.create_subscription(get_message(k),t,receiver(t,k),qos))
        while time.monotonic()-start<8 and not stops and len(counts)<len(bindings):
            rclpy.spin_once(node,timeout_sec=.025)
        encoded=json.dumps(snapshot(),allow_nan=False)
        if len(encoded.encode())>49152:raise ValueError('RESULT_OUTPUT_BOUND')
        print(encoded,flush=True)
        return 10 if stops else 0
    finally:
        node.destroy_node();rclpy.shutdown()

raise SystemExit(sample('safety'))
