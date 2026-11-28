"""Single bounded subscription-only robot_1/domain1 diagnostic, no control API.

Retains first/last samples with total counts: not a lossless flight recorder.
Nonzero odometry is conservatively referred for review, never scored as a
physical-motion failure or assigned an invented tolerance.
"""
import collections
import json
import math
import os
import sys
import time


def safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return {'nonfinite_float': str(value)}
    if isinstance(value, dict):
        return {k: safe(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [safe(v) for v in value]
    return value


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '1' or os.environ.get('ROBOT_NAME') != 'robot_1':
        raise RuntimeError('exact target environment not established')
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import (qos_profile_sensor_data, QoSProfile,
                          ReliabilityPolicy, DurabilityPolicy)
    from mavros_msgs.msg import State, ExtendedState
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String
    from action_msgs.msg import GoalStatusArray
    from rosidl_runtime_py.convert import message_to_ordereddict

    start = time.monotonic()
    stop = []
    channels = {}
    latest = {}
    subscriptions = []
    odom = {'count': 0, 'initial_position_m': None, 'latest_position_m': None,
            'max_displacement_from_first_m': 0.0, 'max_reported_speed_m_s': 0.0}

    def reason(text):
        if text not in stop:
            stop.append(text)

    rclpy.init(args=[])
    node = rclpy.create_node('rrm_m02a_r2_state_probe', enable_rosout=False,
                            start_parameter_services=False, use_global_arguments=False,
                            parameter_overrides=[Parameter('use_sim_time', value=True)])
    types = {
        '/robot_1/interface/mavros/state': (State, 'mavros_msgs/msg/State'),
        '/robot_1/interface/mavros/extended_state': (ExtendedState, 'mavros_msgs/msg/ExtendedState'),
        '/robot_1/odometry_conversion/odometry': (Odometry, 'nav_msgs/msg/Odometry'),
        '/robot_1/interface/actuation_ready': (Bool, 'std_msgs/msg/Bool'),
        '/robot_1/interface/actuation_status': (String, 'std_msgs/msg/String'),
    }
    critical_topics = set(types)
    status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def callback_for(topic):
        def callback(msg, info):
            receipt = time.monotonic_ns()
            fields = message_to_ordereddict(msg)
            header = getattr(msg, 'header', None)
            stamp = header.stamp if header is not None else None
            get_info = (lambda key: info.get(key)) if isinstance(info, dict) else (lambda key: getattr(info, key, None))
            gid = get_info('publisher_gid')
            row = {'receipt_monotonic_ns': receipt, 'receipt_wall_ns': time.time_ns(),
                   'observer_ros_now_ns': node.get_clock().now().nanoseconds,
                   'source_header_stamp_ns': stamp.sec*10**9+stamp.nanosec if stamp else None,
                   'rmw_source_timestamp': get_info('source_timestamp'),
                   'rmw_received_timestamp': get_info('received_timestamp'),
                   'publisher_gid_hex': bytes(gid).hex() if gid is not None else None,
                   'message': safe(fields)}
            channel = channels[topic]
            channel['count'] += 1
            if len(channel['first']) < 2:
                channel['first'].append(row)
            else:
                channel['last'].append(row)
            latest[topic] = row
            if isinstance(msg, State):
                if msg.armed:
                    reason('ARMED_STATE_OBSERVED')
                if not msg.connected:
                    reason('MAVROS_DISCONNECTED')
            elif isinstance(msg, ExtendedState):
                if msg.landed_state in (2, 3, 4):
                    reason('NON_GROUNDED_LANDED_STATE')
            elif isinstance(msg, GoalStatusArray):
                if any(s.status in (1, 2, 3) for s in msg.status_list):
                    reason('ACTIVE_OR_PENDING_GOAL_REQUIRES_REVIEW')
            elif isinstance(msg, Odometry):
                p = msg.pose.pose.position
                v = msg.twist.twist.linear
                xyz = [p.x, p.y, p.z]
                velocity = [v.x, v.y, v.z]
                if not all(math.isfinite(x) for x in xyz+velocity):
                    reason('NONFINITE_CRITICAL_ODOMETRY')
                else:
                    odom['count'] += 1
                    if odom['initial_position_m'] is None:
                        odom['initial_position_m'] = xyz
                    odom['latest_position_m'] = xyz
                    odom['max_displacement_from_first_m'] = max(
                        odom['max_displacement_from_first_m'], math.dist(xyz, odom['initial_position_m']))
                    odom['max_reported_speed_m_s'] = max(odom['max_reported_speed_m_s'], math.sqrt(sum(x*x for x in velocity)))
            if critical_topics <= set(latest) and (odom['max_reported_speed_m_s'] > 0 or
                                           odom['max_displacement_from_first_m'] > 0):
                reason('NONZERO_ODOMETRY_MOTION_UNRESOLVED')
        return callback

    # Brief discovery is part of this one bounded probe, not a ROS CLI daemon.
    while time.monotonic()-start < 0.5:
        rclpy.spin_once(node, timeout_sec=0.05)
    graph = dict(node.get_topic_names_and_types())
    for action in ('takeoff', 'land', 'fixed_trajectory', 'navigate', 'exploration'):
        topic = '/robot_1/tasks/'+action+'/_action/status'
        if topic in graph:
            types[topic] = (GoalStatusArray, 'action_msgs/msg/GoalStatusArray')
    for topic, (constructor, type_name) in types.items():
        if topic in graph and graph[topic] != [type_name]:
            reason('TOPIC_TYPE_CONFLICT:'+topic)
            continue
        channels[topic] = {'type': type_name, 'count': 0, 'first': [],
                           'last': collections.deque(maxlen=2)}
        subscriptions.append(node.create_subscription(
            constructor, topic, callback_for(topic),
            status_qos if constructor is GoalStatusArray else qos_profile_sensor_data))
    while time.monotonic()-start < 8 and not stop:
        rclpy.spin_once(node, timeout_sec=0.05)
    final_graph = dict(node.get_topic_names_and_types())
    for channel in channels.values():
        channel['last'] = list(channel['last'])
        channel['retention'] = 'first two / last two; count covers all callbacks; not lossless'
    report = {'schema': 'rrm-state-probe/v1', 'scope': 'READ_ONLY_DIAGNOSTIC',
              'target': 'robot_1', 'ros_domain_id': os.environ['ROS_DOMAIN_ID'],
              'elapsed_steady_s': time.monotonic()-start, 'stop_reasons': stop,
              'channels': channels, 'odometry_observations': odom,
              'observed_topic_types': {t: final_graph.get(t) for t in channels},
              'authority': 'UNVERIFIED; missing/terminal status is not proof of exclusivity',
              'motion_limit': 'No numerical acceptance tolerance invented; nonzero odometry requires review, not proof of physical motion',
              'system_acceptance': 'NOT_ESTABLISHED', 'retry_count': 0}
    node.destroy_node()
    rclpy.shutdown()
    raw = json.dumps(report, allow_nan=False).encode()
    if len(raw) > 65535:
        print(json.dumps({'schema': 'rrm-state-probe/v1', 'capture_health': 'FAIL_OUTPUT_LIMIT',
                          'stop_reasons': ['EVIDENCE_CAPTURE_FAILURE'], 'system_acceptance': 'NOT_ESTABLISHED'}))
        return 21
    print(raw.decode(), flush=True)
    return 10 if stop else 0


if __name__ == '__main__':
    sys.exit(main())
