"""Two-channel initial state preflight only, not a full SIL observer.

unsafe and callback_metadata are injected verbatim from the unchanged reviewed
observer. Independent stationarity/authority still required for full admission.
"""
import json
import os
import time


def current_state():
    if os.environ.get('ROS_DOMAIN_ID') != '1' or os.environ.get('ROBOT_NAME') != 'robot_1':
        raise ValueError('TARGET')
    import rclpy
    from mavros_msgs.msg import State, ExtendedState
    from rclpy.qos import qos_profile_sensor_data
    from rosidl_runtime_py.convert import message_to_ordereddict
    rclpy.init(args=[])
    node = rclpy.create_node('rrm_m02r19_initial_state', enable_rosout=False,
                             start_parameter_services=False, use_global_arguments=False)
    start = time.monotonic()
    seen = set();messages = [];stops = [];subscriptions = []
    bindings = {'/robot_1/interface/mavros/state': (State, 'mavros_msgs/msg/State'),
                '/robot_1/interface/mavros/extended_state': (ExtendedState, 'mavros_msgs/msg/ExtendedState')}
    def callback(topic, expected):
        def receive(msg, info):
            fields = message_to_ordereddict(msg)
            if topic.endswith('/mavros/state'):
                if type(fields.get('armed')) is not bool or type(fields.get('connected')) is not bool:
                    raise ValueError('MALFORMED_VEHICLE_STATE')
            elif type(fields.get('landed_state')) is not int or not 0 <= fields['landed_state'] <= 4:
                raise ValueError('MALFORMED_EXTENDED_STATE')
            record = dict(topic=topic,type=expected,message=fields,
                          receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),
                          metadata=callback_metadata(info))
            if len(json.dumps(record,allow_nan=False).encode()) > 4096:
                raise ValueError('MESSAGE_OUTPUT_BOUND')
            if len(messages)>=16:raise ValueError('MESSAGE_COUNT_BOUND')
            messages.append(record);seen.add(topic)
            reason = unsafe(topic, fields, {})
            if reason:stops.append(reason)
            if topic.endswith('/extended_state') and fields['landed_state'] == 0:
                stops.append('GROUNDED_STATE_UNKNOWN')
        return receive
    try:
        for topic,(kind,expected) in bindings.items():
            subscriptions.append(node.create_subscription(kind,topic,callback(topic,expected),qos_profile_sensor_data))
        while time.monotonic()-start < 8 and not stops and len(seen)<2:
            rclpy.spin_once(node,timeout_sec=.025)
        result = dict(schema='rrm-initial-state/v1',scope='Initial2-channel state only; no odometry/truth or stationarity claim',
                      messages=messages,missing_topics=sorted(set(bindings)-seen),stop_reasons=stops,
                      elapsed_s=time.monotonic()-start,stationarity='UNVERIFIED',authority='UNVERIFIED',
                      full_sil_admitted=False)
        encoded=json.dumps(result,allow_nan=False)
        if len(encoded.encode())>49152:raise ValueError('RESULT_OUTPUT_BOUND')
        print(encoded,flush=True)
        return 10 if stops else (0 if len(seen)==2 else 11)
    finally:
        node.destroy_node();rclpy.shutdown()
