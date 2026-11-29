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
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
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
                qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            subscriptions.append(node.create_subscription(get_message(k),t,receiver(t,k),qos))
        while time.monotonic()-start<8 and not stops and len(counts)<len(bindings):
            rclpy.spin_once(node,timeout_sec=.025)
        encoded=json.dumps(snapshot(),allow_nan=False)
        if len(encoded.encode())>49152:raise ValueError('RESULT_OUTPUT_BOUND')
        print(encoded,flush=True)
        return 10 if stops else 0
    finally:
        node.destroy_node();rclpy.shutdown()
