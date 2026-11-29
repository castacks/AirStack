import sys,types
m=types.ModuleType("capture")
sys.modules["capture"]=m
exec('"""Bounded startup records. No ROS, process signalling, or vehicle APIs."""\nimport base64\nimport json\nimport os\nfrom pathlib import Path\nimport time\n\n\nclass Records:\n    def __init__(self, path, limit=64*1024*1024):\n        self.file=Path(path).open(\'xb\')\n        self.limit=limit\n        self.count=self.bytes=0\n        self.put(\'capture_start\',dict(limit_bytes=limit))\n\n    def put(self,kind,data):\n        row=dict(sequence=self.count,receipt_wall_ns=time.time_ns(),receipt_monotonic_ns=time.monotonic_ns(),kind=kind,data=data)\n        raw=(json.dumps(row,allow_nan=False,separators=(\',\',\':\'))+\'\\n\').encode()\n        if len(raw)>131072 or self.bytes+len(raw)>self.limit:\n            raise ValueError(\'CAPTURE_BYTE_LIMIT\')\n        self.file.write(raw);self.file.flush()\n        self.count+=1;self.bytes+=len(raw)\n\n    def close(self):\n        self.file.flush();os.fsync(self.file.fileno());self.file.close()\n\n\ndef marker(path,data):\n    with Path(path).open(\'x\') as file:\n        json.dump(data,file,allow_nan=False);file.flush();os.fsync(file.fileno())\n\n\ndef process_event(writer,kind,event):\n    action=event.action\n    detail=getattr(action,\'process_details\',{})\n    data=dict(pid=getattr(event,\'pid\',None),name=getattr(event,\'process_name\',None),\n              cmd=[str(x) for x in detail.get(\'cmd\',[])],returncode=getattr(event,\'returncode\',None))\n    if kind==\'process_io\':\n        data.update(stream=\'stdout\' if event.from_stdout else \'stderr\' if event.from_stderr else \'stdin\',raw_base64=base64.b64encode(event.text).decode())\n    writer.put(kind,data)\n',m.__dict__)
CONFIG={'workflow_path': 'RRM/inputs/osmo/airstack-live-replan-ore-proj-one-gpu.yaml', 'released': True, 'simulation_only_confirmed': True, 'run_id': 'airstack-live-replan-ore-proj-one-gpu-4:M02-R13-20261129T033115Z', 'operator': 'Program Director (PD), current availability confirmed by M02-R13 live release', 'stop_procedure': 'PD currently available with OSMO cancellation access for airstack-live-replan-ore-proj-one-gpu-4. Codex terminates only owned diagnostic via reviewed supervisor. No workflow cancellation executed/tested, no immediate disarm/landing guarantee.', 'robot_container_id': '389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb', 'duration_s': 8, 'limit_bytes': 4194304, 'output': '/tmp/rrm-f00-m02-r13-20261129T033115Z', 'sensors': {'/robot_1/sensors/ouster/point_cloud_raw': 'sensor_msgs/msg/PointCloud2', '/robot_1/sensors/front_stereo/left/image_rect': 'sensor_msgs/msg/Image'}, 'tf_topics': ['/tf', '/tf_static'], 'source_configuration': 'CFG-F00-M02-OBS-01 existing SUT; exact R12 corrected observer/session/supervisor/writer hashes verified', 'sensor_binding_status': 'Existing approved exact channels retained; initial state acquired by observer; no topic/control scope expansion.', 'workflow_id': 'airstack-live-replan-ore-proj-one-gpu-4', 'task': 'workspace', 'workspace_hostname': 'bd3136cd8e5e432f-f0ef8a08b1784733', 'repeat_release_status': 'M02-R13 independent PD release: exactly one8s/4MiB corrected R12 observation, no retry', 'simulation_scope': 'Fresh selected MAVROS->Isaac/PX4 SITL target verified, no known physical-FC descriptor in selected processes. Universal device/network isolation not asserted.'}
"""Exact-topic F00 observation child. Prepared by f00_sil_session; never launches SUT.

Records is the unchanged M04B-1 byte-limited writer, injected by the preparer.
ROS imports occur only after explicit target/release checks. No control clients.
"""
import math
import os
import re
import threading
import time

PREFIX = '/robot_1/'
TOPICS = {
    PREFIX+'interface/mavros/state': 'mavros_msgs/msg/State',
    PREFIX+'interface/mavros/extended_state': 'mavros_msgs/msg/ExtendedState',
    PREFIX+'interface/mavros/local_position/odom': 'nav_msgs/msg/Odometry',
    PREFIX+'odometry_conversion/odometry': 'nav_msgs/msg/Odometry',
    PREFIX+'interface/actuation_ready': 'std_msgs/msg/Bool',
    PREFIX+'interface/actuation_status': 'std_msgs/msg/String',
    '/clock': 'rosgraph_msgs/msg/Clock',
}
TOPICS.update({PREFIX+'tasks/'+a+'/_action/status': 'action_msgs/msg/GoalStatusArray'
               for a in ('takeoff', 'land', 'fixed_trajectory', 'navigate', 'exploration')})
TOPICS.update({PREFIX+'behavior/drone_safety_monitor/'+t: 'std_msgs/msg/'+k
               for t, k in [('state_estimate_timed_out', 'Bool'), ('state_health_reason', 'String'),
                             ('pause_escalation_required', 'Bool'), ('pause_intervention_status', 'String')]})
SERVICES = {PREFIX+'interface/robot_command': 'airstack_msgs/srv/RobotCommand',
            PREFIX+'trajectory_controller/set_trajectory_mode': 'airstack_msgs/srv/TrajectoryMode'}
SENSOR_TYPES = {'sensor_msgs/msg/'+s for s in ('Image', 'PointCloud2', 'Imu', 'NavSatFix')}


def validate(config):
    if config.get('released') is not True or config.get('simulation_only_confirmed') is not True:
        raise ValueError('PD_RELEASE_AND_SIMULATION_EXCLUSION_REQUIRED')
    for key in ('run_id', 'operator', 'stop_procedure', 'robot_container_id'):
        if not isinstance(config.get(key), str) or not config[key].strip():
            raise ValueError('TARGET_BINDING_REQUIRED:'+key)
    if os.environ.get('ROS_DOMAIN_ID') != '1' or os.environ.get('ROBOT_NAME') != 'robot_1':
        raise ValueError('TARGET_DOMAIN_OR_NAMESPACE')
    if config.get('duration_s') != 8 or config.get('limit_bytes') != 4194304:
        raise ValueError('FIXED_OBSERVATION_BOUNDS')
    if len(config.get('sensors', {})) > 4:
        raise ValueError('SENSOR_BOUND')
    for topic, kind in config.get('sensors', {}).items():
        if not topic.startswith(PREFIX+'sensors/') or kind not in SENSOR_TYPES:
            raise ValueError('SENSOR_BINDING')
    if set(config.get('tf_topics', [])) - {'/tf', '/tf_static'}:
        raise ValueError('TF_BINDING')


def payload(message, kind, convert):
    if kind in SENSOR_TYPES:
        return {'header': convert(message.header), 'retention': 'HEADER_ONLY'}
    if kind == 'tf2_msgs/msg/TFMessage':
        if len(message.transforms) > 64:
            raise ValueError('TF_CALLBACK_BOUND')
    return convert(message)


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


def graph_identity(name, namespace):
    """Classify raw endpoint metadata without creating a ROS node identity.

    rcl's by-node API explicitly maps empty namespace to root, but rejects a
    relative namespace. Keep valid relative syntax distinct from malformed data.
    Bare DDS markers are not ROS names even when their text looks token-valid.
    """
    result = {'query_namespace': None, 'status': 'UNAVAILABLE', 'reason': None}
    markers = {'_CREATED_BY_BARE_DDS_APP_', '_NODE_NAME_UNKNOWN_', '_NODE_NAMESPACE_UNKNOWN_'}
    if (isinstance(name, str) and name in markers) or (isinstance(namespace, str) and namespace in markers):
        result['reason'] = 'UNSUPPORTED_NON_ROS_OR_UNKNOWN_IDENTITY'
        return result
    token = r'[A-Za-z_][A-Za-z0-9_]*'
    if not isinstance(name, str) or not re.fullmatch(token, name) or len(name) > 255:
        result['reason'] = 'MALFORMED_NODE_NAME'
        return result
    if not isinstance(namespace, str) or len(namespace) > 245:
        result['reason'] = 'MALFORMED_NAMESPACE'
        return result
    if namespace in ('', '/'):
        result.update(query_namespace='/', status='QUERYABLE',
                      reason='EMPTY_NAMESPACE_IS_ROOT' if namespace == '' else None)
        return result
    absolute = namespace.startswith('/')
    parts = namespace[1:].split('/') if absolute else namespace.split('/')
    if any(not re.fullmatch(token, part) for part in parts):
        result['reason'] = 'MALFORMED_NAMESPACE'
        return result
    if not absolute:
        result['reason'] = 'VALID_RELATIVE_NAMESPACE_UNSUPPORTED_BY_NODE_API'
        return result
    result.update(query_namespace=namespace, status='QUERYABLE')
    return result


def graph(node, topics, missing_node_error=(), deadline=None, cancelled=None):
    result = {}; nodes = {('trajectory_control_node', '/robot_1/trajectory_controller'),
                          ('robot_interface', '/robot_1/interface')}; total = 0
    unavailable = []; attempted = []; scanned_topics = []; limitations = []
    def expired():
        return (cancelled is not None and cancelled()) or (deadline is not None and time.monotonic() >= deadline)
    for topic, expected in topics.items():
        if expired():
            limitations.append({'query': 'get_publishers_info_by_topic', 'topic': topic, 'reason': 'DISCOVERY_BUDGET_OR_CANCELLATION'})
            break
        scanned_topics.append(topic)
        endpoints = node.get_publishers_info_by_topic(topic)
        total += len(endpoints)
        if len(endpoints) > 8 or total > 64:
            raise ValueError('ENDPOINT_BOUND')
        result[topic] = []
        for ep in endpoints:
            if ep.topic_type != expected:
                raise ValueError('TOPIC_TYPE_CONFLICT:'+topic)
            identity = graph_identity(ep.node_name, ep.node_namespace)
            result[topic].append(dict(node_name=ep.node_name, node_namespace=ep.node_namespace,
                type=ep.topic_type, gid=bytes(ep.endpoint_gid).hex(), service_discovery=identity))
            if identity['status'] == 'QUERYABLE':
                nodes.add((ep.node_name, identity['query_namespace']))
            else:
                unavailable.append(dict(topic=topic, node_name=ep.node_name,
                    node_namespace=ep.node_namespace, reason=identity['reason']))
    if len(nodes) > 16:
        raise ValueError('NODE_BOUND')
    services = {}
    for name, namespace in sorted(nodes):
        if expired():
            limitations.append(dict(query='get_service_names_and_types_by_node',
                node_name=name, node_namespace=namespace, reason='DISCOVERY_BUDGET_OR_CANCELLATION'))
            break
        attempted.append(dict(node_name=name, node_namespace=namespace))
        try:
            found = node.get_service_names_and_types_by_node(name, namespace)
        except missing_node_error as exc:
            # Only the installed typed missing-node race is noncritical.
            raw = [dict(topic=t, node_name=e['node_name'], node_namespace=e['node_namespace'])
                   for t, entries in result.items() for e in entries
                   if e['node_name'] == name and e['service_discovery']['query_namespace'] == namespace]
            unavailable.append(dict(query='get_service_names_and_types_by_node',
                node_name=name, node_namespace=namespace, original_endpoint_identities=raw,
                reason='NODE_NOT_AVAILABLE', exception_type=type(exc).__module__+'.'+type(exc).__qualname__,
                exception_message=str(exc)[:512], exception_message_truncated=len(str(exc)) > 512))
            continue  # no retry of this query
        for service, types in found:
            if service in SERVICES:
                services[service] = types
                if types != [SERVICES[service]]:
                    raise ValueError('SERVICE_TYPE_CONFLICT:'+service)
    return {'publishers': result, 'services': services,
            'queried_nodes': attempted, 'planned_nodes': [dict(node_name=n, node_namespace=ns) for n, ns in sorted(nodes)],
            'scanned_topics': scanned_topics, 'discovery_limitations': limitations,
            'unavailable_service_discovery': unavailable,
            'service_discovery_complete': not unavailable and not limitations,
            'authority': 'UNVERIFIED; endpoint discovery/status silence is not exclusivity'}


class DiscoveryWorker:
    """One graph snapshot, no writer/callback access and no live retries.

    Native graph calls are local-cache reads, but cannot be preempted by Python.
    A stuck call is detected at bounded join and remains a hard cleanup failure;
    the existing owned-process supervisor supplies the outer hard deadline.
    """
    def __init__(self, node, topics, missing_node_error, budget_s=2.0):
        self.cancelled = threading.Event()
        self.done = threading.Event()
        self.result = None
        self.error = None
        self.taken = False
        self.deadline = time.monotonic()+budget_s
        def run():
            try:
                self.result = graph(node, topics, missing_node_error=missing_node_error,
                                    deadline=self.deadline, cancelled=self.cancelled.is_set)
            except Exception as exc:
                self.error = exc
            finally:
                self.done.set()
        self.thread = threading.Thread(target=run, name='rrm_one_shot_discovery', daemon=True)
        self.thread.start()

    def poll(self):
        if not self.done.is_set() or self.taken:
            return None
        self.taken = True
        if self.error is not None:
            raise self.error  # critical discovery/integrity errors remain fatal
        return self.result

    def finish(self):
        self.cancelled.set()
        self.thread.join(timeout=.2)
        if self.thread.is_alive():
            raise RuntimeError('DISCOVERY_WORKER_NOT_TERMINATED')


def observe(config):
    validate(config)
    # These imports are deliberately below the default-deny validation.
    import rclpy
    from rclpy.node import NodeNameNonExistentError
    from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                           qos_profile_sensor_data)
    from rosidl_runtime_py.utilities import get_message
    from rosidl_runtime_py.convert import message_to_ordereddict
    from capture import Records
    from pathlib import Path

    output = Path(config['output'])
    output.mkdir(exist_ok=False)  # unique diagnostic output only; never overwrite
    writer = Records(output/'telemetry.jsonl', config['limit_bytes'])
    node = None; initialized = False; stop = []; counts = {}; initial = {}; edges = set()
    start = time.monotonic(); subscriptions = []; discovery = None
    try:
        rclpy.init(args=[]); initialized = True
        node = rclpy.create_node('rrm_f00_sil_observer', enable_rosout=False,
                                  start_parameter_services=False, use_global_arguments=False)
        topics = dict(TOPICS, **config.get('sensors', {}))
        topics.update({t: 'tf2_msgs/msg/TFMessage' for t in config.get('tf_topics', [])})
        writer.put('observer_identity', config)
        def receive(topic, kind):
            def callback(message, info):
                try:
                    data = payload(message, kind, message_to_ordereddict)
                    if kind == 'tf2_msgs/msg/TFMessage':
                        for transform in data['transforms']:
                            edges.add((transform['header']['frame_id'], transform['child_frame_id']))
                        if len(edges) > 32:
                            raise ValueError('TF_EDGE_BOUND')
                    writer.put('message', dict(topic=topic, type=kind, message=data,
                        **callback_metadata(info)))
                    counts[topic] = counts.get(topic, 0)+1
                    reason = unsafe(topic, data, initial)
                    if reason:
                        stop.append(reason)
                except Exception:
                    stop.append('CALLBACK_OR_CAPTURE_FAILURE')
                    raise
            return callback
        for topic, kind in topics.items():
            qos = qos_profile_sensor_data
            if kind == 'action_msgs/msg/GoalStatusArray' or topic == '/tf_static':
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                  durability=DurabilityPolicy.TRANSIENT_LOCAL)
            subscriptions.append(node.create_subscription(get_message(kind), topic, receive(topic, kind), qos))
        discovered = False
        while time.monotonic()-start < config['duration_s'] and not stop:
            rclpy.spin_once(node, timeout_sec=.025)
            if not stop and discovery is None and time.monotonic()-start >= .5:
                discovery = DiscoveryWorker(node, topics, NodeNameNonExistentError)
            if discovery is not None:
                snapshot = discovery.poll()
                if snapshot is not None:
                    writer.put('graph', snapshot); discovered = True
        if discovery is not None:
            discovery.finish()
            snapshot = discovery.poll()
            if snapshot is not None:
                writer.put('graph', snapshot); discovered = True
        writer.put('observation_end', dict(counts=counts, stop_reasons=stop,
            elapsed_s=time.monotonic()-start, discovery_complete=discovered,
            truth='NOT_OBSERVED', requirement_acceptance='NOT_ESTABLISHED'))
        return 10 if stop else 0
    except Exception:
        # Failure remains a nonzero child exit even when disk is full.
        raise
    finally:
        try:
            if discovery is not None and discovery.thread.is_alive():
                discovery.finish()
            if node is not None:
                node.destroy_node()
        finally:
            try:
                if initialized:
                    rclpy.shutdown()
            finally:
                writer.close()


if __name__ == '__main__':
    raise SystemExit(observe(globals().get('CONFIG', {})))
