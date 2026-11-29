"""Deterministic offline tests. Fake ROS only; no runtime/process fixture."""
import ast
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace, ModuleType
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import f00_sil_observer as observer
import f00_sil_session as session


def config(output):
    return dict(released=True, simulation_only_confirmed=True, run_id='OFFLINE-FIXTURE',
        operator='fixture', stop_procedure='fixture; never operational', robot_container_id='fixture',
        duration_s=8, limit_bytes=4194304, output=str(output), sensors={}, tf_topics=[])


class FakeNode:
    def __init__(self, events=()):
        self.subscriptions = {}; self.events = list(events); self.destroyed = False; self.queries = []
    def create_subscription(self, kind, topic, callback, qos):
        self.subscriptions[topic] = callback
        return callback
    def get_publishers_info_by_topic(self, topic):
        self.queries.append(topic)
        return []
    def get_service_names_and_types_by_node(self, name, namespace):
        return []
    def destroy_node(self): self.destroyed = True


class Integration(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.env = patch.dict(os.environ, ROS_DOMAIN_ID='1', ROBOT_NAME='robot_1')
        self.env.start(); self.addCleanup(self.env.stop)

    def run_observer(self, cfg, events=(), metadata=None, spin_step=.25):
        node = FakeNode(events); clock = [0.]
        ros = ModuleType('rclpy'); ros.init = lambda **kw: None
        ros.create_node = lambda *a, **kw: node
        ros.shutdown = lambda: None
        node_api = ModuleType('rclpy.node')
        node_api.NodeNameNonExistentError = type('NodeNameNonExistentError', (RuntimeError,), {})
        def spin(n, **kw):
            clock[0] += spin_step
            # Yield the real GIL so the independent graph worker runs with fake time.
            __import__('time').sleep(.001)
            if n.events:
                topic, message = n.events.pop(0)
                info = metadata if metadata is not None else SimpleNamespace(publisher_gid=[1], source_timestamp=10)
                n.subscriptions[topic](message, info)
        ros.spin_once = spin
        qos = ModuleType('rclpy.qos')
        qos.QoSProfile = lambda **kw: kw
        qos.ReliabilityPolicy = SimpleNamespace(RELIABLE=1)
        qos.DurabilityPolicy = SimpleNamespace(TRANSIENT_LOCAL=1)
        qos.qos_profile_sensor_data = 'sensor-qos'
        util = ModuleType('rosidl_runtime_py.utilities'); util.get_message = lambda k: k
        conv = ModuleType('rosidl_runtime_py.convert'); conv.message_to_ordereddict = lambda m: m
        spec = importlib.util.spec_from_file_location('capture', session.ROOT/'RRM/engineering/F00-STARTUP-M04B-1/capture.py')
        capture = importlib.util.module_from_spec(spec); spec.loader.exec_module(capture)
        modules = {'rclpy': ros, 'rclpy.node': node_api, 'rclpy.qos': qos, 'rosidl_runtime_py.utilities': util,
                   'rosidl_runtime_py.convert': conv, 'capture': capture}
        with patch.dict(sys.modules, modules), patch.object(observer.time, 'monotonic', side_effect=lambda: clock[0]):
            rc = observer.observe(cfg)
        rows = [json.loads(line) for line in (Path(cfg['output'])/'telemetry.jsonl').read_text().splitlines()]
        self.assertTrue(node.destroyed)
        return rc, rows, node

    def test_dictionary_and_object_callback_metadata(self):
        gid = list(range(1, 25))
        for name, info in [('dict', dict(publisher_gid=gid, source_timestamp=0, received_timestamp=20)),
                           ('object', SimpleNamespace(publisher_gid=bytes(gid), source_timestamp=0, received_timestamp=20))]:
            with self.subTest(representation=name):
                rc, rows, _ = self.run_observer(config(self.root/name),
                    [('/robot_1/interface/mavros/state', {'connected': True, 'armed': False})], metadata=info)
                self.assertEqual(rc, 0)
                message = next(row['data'] for row in rows if row['kind'] == 'message')
                self.assertEqual(message['publisher_gid_hex'], bytes(gid).hex())
                self.assertEqual(message['middleware_source_ns'], 0)
                self.assertEqual(message['middleware_received_ns'], 20)
                self.assertEqual(message['metadata_unavailable'], [])
                self.assertEqual(rows[-1]['kind'], 'observation_end')

    def test_optional_timestamp_absence_explicit(self):
        for info in (dict(publisher_gid=[1]), SimpleNamespace(publisher_gid=bytearray([1])),
                     dict(publisher_gid=memoryview(b'gid'), source_timestamp=None, received_timestamp=None)):
            with self.subTest(info=info):
                result = observer.callback_metadata(info)
                self.assertIsNone(result['middleware_source_ns'])
                self.assertIsNone(result['middleware_received_ns'])
                self.assertEqual(result['metadata_unavailable'], ['source_timestamp', 'received_timestamp'])
        value = observer.callback_metadata({'publisher_gid': [1], 'received_timestamp': 0})
        self.assertEqual(value['middleware_received_ns'], 0)
        self.assertEqual(value['metadata_unavailable'], ['source_timestamp'])

    def test_publisher_identity_missing_or_malformed_does_not_block_recording(self):
        cases = [('missing_dict', {}, 'missing_or_null'),
                 ('missing_object', SimpleNamespace(), 'missing_or_null'),
                 ('none', {'publisher_gid': None}, 'missing_or_null')]
        for n, gid in enumerate(('string', 24, True, [], b'', [0]*24, [-1], [256], [True], [1.5], [1]*65, object())):
            reason = 'empty' if isinstance(gid, (list, bytes)) and len(gid) == 0 else 'all_zero' if n == 5 else 'malformed'
            cases.append(('malformed_'+str(n), {'publisher_gid': gid}, reason))
        for name, info, reason in cases:
            with self.subTest(name=name):
                rc, rows, _ = self.run_observer(config(self.root/name),
                    [('/robot_1/interface/mavros/state', {'connected': True, 'armed': False})], metadata=info)
                self.assertEqual(rc, 0)
                data = next(r['data'] for r in rows if r['kind'] == 'message')
                self.assertIsNone(data['publisher_gid_hex'])
                self.assertEqual(data['publisher_gid_status'], 'UNAVAILABLE')
                self.assertEqual(data['publisher_gid_reason'], reason)
                self.assertIn('publisher_gid', data['metadata_unavailable'])
                self.assertEqual(rows[-1]['kind'], 'observation_end')

    def test_malformed_optional_timestamps_explicit_without_capture_failure(self):
        for field in ('source_timestamp', 'received_timestamp'):
            for value in ('123', True, 1.5, 2**63):
                with self.subTest(field=field, value=value):
                    data = observer.callback_metadata({'publisher_gid': [1], field: value})
                    output = 'middleware_source_ns' if field == 'source_timestamp' else 'middleware_received_ns'
                    self.assertIsNone(data[output])
                    self.assertEqual(data['metadata_issues'][field], 'malformed')
        rc, rows, _ = self.run_observer(config(self.root/'bad-stamp'),
            [('/robot_1/interface/actuation_status', {'data': 'fixture'})],
            metadata={'source_timestamp': 'bad', 'received_timestamp': 456})
        self.assertEqual(rc, 0)
        data = next(r['data'] for r in rows if r['kind'] == 'message')
        self.assertIsNone(data['middleware_source_ns'])
        self.assertEqual(data['middleware_received_ns'], 456)

    def test_jazzy_contract_dictionary_without_gid_records_valid_message(self):
        metadata = {'source_timestamp': 123, 'received_timestamp': 456,
                    'publication_sequence_number': None, 'reception_sequence_number': 7}
        rc, rows, _ = self.run_observer(config(self.root/'jazzy-contract'),
            [('/robot_1/interface/mavros/state', {'connected': True, 'armed': False})], metadata=metadata)
        self.assertEqual(rc, 0)
        data = next(r['data'] for r in rows if r['kind'] == 'message')
        self.assertIsNone(data['publisher_gid_hex'])
        self.assertEqual(data['publisher_gid_reason'], 'missing_or_null')
        self.assertEqual(data['middleware_source_ns'], 123)
        self.assertEqual(data['middleware_received_ns'], 456)
        self.assertEqual(data['message'], {'connected': True, 'armed': False})

    def test_missing_gid_still_stops_on_unsafe_state_and_payload_errors(self):
        for name, topic, message in [('armed', '/robot_1/interface/mavros/state', {'connected': True, 'armed': True}),
                ('airborne', '/robot_1/interface/mavros/extended_state', {'landed_state': 2}),
                ('safety', '/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out', {'data': True}),
                ('goal', '/robot_1/tasks/takeoff/_action/status', {'status_list': [{'status': 1}]})]:
            with self.subTest(name=name):
                rc, rows, node = self.run_observer(config(self.root/name), [(topic, message)], metadata={})
                self.assertEqual(rc, 10)
                self.assertEqual(node.queries, [])
                self.assertTrue(rows[-1]['data']['stop_reasons'])
        with self.assertRaises(KeyError):
            self.run_observer(config(self.root/'malformed-state'),
                [('/robot_1/interface/mavros/state', {'connected': True})], metadata={})
        with self.assertRaises(ValueError):
            self.run_observer(config(self.root/'bad-payload-number'),
                [('/robot_1/interface/actuation_status', {'data': float('nan')})], metadata={})

    def test_missing_gid_retains_output_bound(self):
        with self.assertRaisesRegex(ValueError, 'CAPTURE_BYTE_LIMIT'):
            self.run_observer(config(self.root/'missing-gid-overflow'),
                [('/robot_1/interface/actuation_status', {'data': 'x'*140000})], metadata={})

    def test_dictionary_metadata_preserves_stop_and_output_bound(self):
        metadata = {'publisher_gid': [1], 'source_timestamp': 123, 'received_timestamp': 456}
        rc, rows, node = self.run_observer(config(self.root/'armed-dict'),
            [('/robot_1/interface/mavros/state', {'connected': True, 'armed': True})], metadata=metadata)
        self.assertEqual(rc, 10)
        self.assertEqual(node.queries, [])
        self.assertEqual(rows[-1]['data']['stop_reasons'], ['ARMED_OR_DISCONNECTED'])
        message = next(r['data'] for r in rows if r['kind'] == 'message')
        self.assertTrue(message['message']['armed'])
        self.assertEqual(message['middleware_received_ns'], 456)
        with self.assertRaisesRegex(ValueError, 'CAPTURE_BYTE_LIMIT'):
            self.run_observer(config(self.root/'dict-overflow'),
                [('/robot_1/interface/actuation_status', {'data': 'x'*140000})], metadata=metadata)

    def test_dictionary_metadata_cumulative_four_MiB_bound(self):
        cfg = config(self.root/'cumulative-bound')
        events = [('/robot_1/interface/actuation_status', {'data': 'x'*70000}) for _ in range(64)]
        with self.assertRaisesRegex(ValueError, 'CAPTURE_BYTE_LIMIT'):
            self.run_observer(cfg, events, metadata={'publisher_gid': [1]}, spin_step=.125)
        path = Path(cfg['output'])/'telemetry.jsonl'
        self.assertLessEqual(path.stat().st_size, 4194304)
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertGreater(sum(r['kind'] == 'message' for r in rows), 50)
        self.assertFalse(any(r['kind'] == 'observation_end' for r in rows))

    def test_default_denial_before_ros_import(self):
        with self.assertRaisesRegex(ValueError, 'PD_RELEASE'): observer.observe({})
        self.assertNotIn('rclpy', sys.modules)

    def test_wrong_domain(self):
        with patch.dict(os.environ, ROS_DOMAIN_ID='99'):
            with self.assertRaisesRegex(ValueError, 'TARGET_DOMAIN'): observer.validate(config(self.root/'run'))

    def test_fixed_time_and_sensor_bounds(self):
        for change in ({'duration_s': 9}, {'limit_bytes': 999}, {'sensors': {'/bad': 'sensor_msgs/msg/Image'}}, {'tf_topics': ['/control']}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                observer.validate(dict(config(self.root/'run'), **change))

    def test_normal_capture_narrow_graph_and_end(self):
        rc, rows, node = self.run_observer(config(self.root/'run'))
        self.assertEqual(rc, 0)
        self.assertEqual(rows[-1]['kind'], 'observation_end')
        self.assertEqual(set(node.queries), set(observer.TOPICS))
        self.assertEqual(len(node.queries), len(observer.TOPICS))
        self.assertLessEqual(rows[-1]['data']['elapsed_s'], 8)

    def test_unsafe_state_stops_before_discovery(self):
        for name, topic, message in [
            ('armed', '/robot_1/interface/mavros/state', {'armed': True, 'connected': True}),
            ('disconnected', '/robot_1/interface/mavros/state', {'armed': False, 'connected': False}),
            ('airborne', '/robot_1/interface/mavros/extended_state', {'landed_state': 2}),
            ('unknown', '/robot_1/interface/mavros/extended_state', {'landed_state': 0}),
            ('goal', '/robot_1/tasks/takeoff/_action/status', {'status_list': [{'status': 1}]}),
            ('safety', '/robot_1/behavior/drone_safety_monitor/state_estimate_timed_out', {'data': True})]:
            with self.subTest(name=name):
                rc, rows, node = self.run_observer(config(self.root/name), [(topic, message)])
                self.assertEqual(rc, 10); self.assertEqual(node.queries, [])
                self.assertTrue(rows[-1]['data']['stop_reasons'])

    def test_motion_nonfinite_and_displacement(self):
        def odom(x=0., v=0.):
            return {'pose': {'pose': {'position': {'x': x, 'y': 0., 'z': 0.}}},
                    'twist': {'twist': {'linear': {'x': v, 'y': 0., 'z': 0.}}}}
        topic = '/robot_1/odometry_conversion/odometry'; initial = {}
        self.assertIsNone(observer.unsafe(topic, odom(), initial))
        self.assertEqual(observer.unsafe(topic, odom(x=.01), initial), 'MOTION_UNRESOLVED')
        self.assertEqual(observer.unsafe(topic, odom(v=.1), {}), 'MOTION_UNRESOLVED')
        self.assertEqual(observer.unsafe(topic, odom(x=float('nan')), {}), 'NONFINITE_ODOMETRY')

    def test_sensor_header_only_and_tf_bound(self):
        msg = SimpleNamespace(header={'stamp': {'sec': 1, 'nanosec': 2}, 'frame_id': 'ouster'}, data=b'large')
        self.assertEqual(observer.payload(msg, 'sensor_msgs/msg/PointCloud2', lambda m: m)['header'], msg.header)
        with self.assertRaisesRegex(ValueError, 'TF_CALLBACK_BOUND'):
            observer.payload(SimpleNamespace(transforms=[None]*65), 'tf2_msgs/msg/TFMessage', lambda m: m)

    def test_endpoint_type_and_count(self):
        node = FakeNode(); node.get_publishers_info_by_topic = lambda t: [SimpleNamespace(topic_type='bad')]
        with self.assertRaisesRegex(ValueError, 'TYPE_CONFLICT'): observer.graph(node, {'/clock': 'good'})
        node.get_publishers_info_by_topic = lambda t: [None]*9
        with self.assertRaisesRegex(ValueError, 'ENDPOINT_BOUND'): observer.graph(node, {'/clock': 'good'})

    def test_service_type_conflict(self):
        node = FakeNode()
        node.get_service_names_and_types_by_node = lambda *a: [('/robot_1/interface/robot_command', ['wrong/srv/Type'])]
        with self.assertRaisesRegex(ValueError, 'SERVICE_TYPE_CONFLICT'):
            observer.graph(node, {})

    def test_tf_and_sensor_registration_in_capture(self):
        cfg = config(self.root/'run')
        topic = '/robot_1/sensors/ouster/point_cloud_raw'
        cfg['sensors'] = {topic: 'sensor_msgs/msg/PointCloud2'}
        cfg['tf_topics'] = ['/tf']
        header = {'stamp': {'sec': 1, 'nanosec': 0}, 'frame_id': 'ouster'}
        cloud = SimpleNamespace(header=header, data=b'never serialized')
        class TF(dict):
            @property
            def transforms(self): return self['transforms']
        transform = {'header': header, 'child_frame_id': 'base_link',
                     'transform': {'translation': {'x': 0}, 'rotation': {'w': 1}}}
        rc, rows, node = self.run_observer(cfg, [(topic, cloud), ('/tf', TF(transforms=[transform]))])
        self.assertEqual(rc, 0)
        data = [r['data']['message'] for r in rows if r['kind'] == 'message']
        self.assertEqual(data[0]['retention'], 'HEADER_ONLY')
        self.assertNotIn('data', data[0])
        self.assertEqual(data[1]['transforms'][0]['child_frame_id'], 'base_link')

    def test_capture_failure_and_no_clobber(self):
        self.root.joinpath('run').mkdir()
        with self.assertRaises(FileExistsError): self.run_observer(config(self.root/'run'))
        # The reused writer is byte-bounded; a callback exceeding its cap fails closed.
        cfg = config(self.root/'overflow')
        with self.assertRaises(ValueError):
            self.run_observer(cfg, [('/robot_1/interface/actuation_status', {'data': 'x'*140000})])

    def test_prepare_missing_workflow_no_substitution(self):
        cfg = config(self.root/'runtime'); cfg['workflow_path'] = str(self.root/session.SELECTED)
        with self.assertRaises(FileNotFoundError): session.prepare(cfg, self.root/'prepared')
        cfg['workflow_path'] = str(self.root/'airstack-live-replan-ore-proj.yaml')
        with self.assertRaisesRegex(ValueError, 'SELECTED_WORKFLOW'): session.prepare(cfg, self.root/'prepared')

    def evidence(self, events=()):
        workflow = self.root/session.SELECTED
        workflow.write_text('# OFFLINE TEST FIXTURE ONLY\nworkflow: {}\n')
        cfg = config(self.root/'run'); cfg['workflow_path'] = str(workflow)
        prepared = self.root/'prepared'; manifest = session.prepare(cfg, prepared)
        rc, rows, node = self.run_observer(cfg, events)
        (self.root/'run/manifest.json').write_text(json.dumps(manifest))
        (self.root/'run/supervisor.json').write_text(json.dumps({'cleanup_status': 'PASS', 'child_returncode': rc,
            'child_source_sha256': manifest['source_sha256']}))
        return self.root/'run'

    def test_generated_default_request_refuses_before_ros(self):
        cfg = config(self.root/'runtime'); cfg['released'] = False
        workflow = self.root/session.SELECTED; workflow.write_text('# OFFLINE FIXTURE\n')
        cfg['workflow_path'] = str(workflow)
        prepared = self.root/'prepared'; session.prepare(cfg, prepared)
        request = json.loads((prepared/'request.json').read_text())
        self.assertLessEqual(len(request['source'].encode()), 65536)
        self.assertEqual(request['deadline_s'], 12)
        with patch.dict(sys.modules), self.assertRaisesRegex(ValueError, 'PD_RELEASE'):
            exec(compile(request['source'], 'prepared-default', 'exec'), {'__name__': '__main__'})
        self.assertNotIn('rclpy', sys.modules)
        self.assertFalse((self.root/'runtime').exists())

    def test_evaluate_no_requirement_passes_missing_signals(self):
        result = session.evaluate(self.evidence())
        self.assertFalse(result['evidence_errors'])
        self.assertEqual(result['test_evidence_entry'], 'BLOCKED')
        self.assertEqual(result['current_state']['status'], 'BLOCKED')
        self.assertEqual(len(result['requirements']), 29)
        self.assertEqual(sum(r['status'] == 'OUT_OF_SCOPE' for r in result['requirements']), 1)
        self.assertTrue(all(r['status'] != 'PASS' for r in result['requirements']))
        self.assertEqual(result['observations']['/clock']['status'], 'NOT TESTED')

    def test_evaluate_clock_and_header_characterization(self):
        topic = '/clock'
        events = [(topic, {'clock': {'sec': n, 'nanosec': 0}}) for n in (1, 2, 2, 1)]
        result = session.evaluate(self.evidence(events))
        self.assertEqual(result['timestamp_characterization'][topic]['nonpositive_steps'], 2)
        self.assertEqual(result['cards']['SIL-03']['status'], 'NOT TESTED')

    def test_evaluate_tampered_supervisor_and_truncated_capture(self):
        directory = self.evidence()
        supervisor = json.loads((directory/'supervisor.json').read_text()); supervisor['child_source_sha256'] = 'wrong'
        supervisor['cleanup_status'] = 'FAIL'
        (directory/'supervisor.json').write_text(json.dumps(supervisor))
        p = directory/'telemetry.jsonl'; p.write_bytes(p.read_bytes().splitlines(keepends=True)[0])
        result = session.evaluate(directory)
        self.assertEqual(result['entry'], 'BLOCKED')
        self.assertIn('CHILD_SOURCE_IDENTITY_MISMATCH', result['evidence_errors'])
        self.assertIn('CLIENT_EXIT_OR_CLEANUP_UNVERIFIED', result['evidence_errors'])

    def test_evaluate_missing_evidence(self):
        self.assertEqual(session.evaluate(self.root)['entry'], 'BLOCKED')

    def test_no_control_or_whole_graph_apis(self):
        tree = ast.parse(Path(observer.__file__).read_text())
        calls = {n.func.attr for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
        self.assertFalse(calls & {'create_client', 'create_publisher', 'create_service', 'publish', 'call_async',
            'send_goal_async', 'cancel_goal_async', 'get_topic_names_and_types', 'get_service_names_and_types',
            'get_node_names_and_namespaces', 'Popen', 'system'})
        self.assertIn('get_publishers_info_by_topic', calls)


if __name__ == '__main__':
    unittest.main()
