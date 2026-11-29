"""R17 metadata stop reproduction; fake ROS only, no live retries."""
import contextlib
import io
import json
import os
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
SOURCE = ROOT/'RRM/engineering/F00-SIL-M02-R15/prepared-discovery-source.py'


class MetadataStopTests(unittest.TestCase):
    def run_fake(self, topics, endpoints=()):
        calls = []
        fake = ModuleType('rclpy')
        fake.init = lambda **k:calls.append('init')
        fake.shutdown = lambda:calls.append('shutdown')
        class Node:
            def destroy_node(self):calls.append('destroy')
            def get_topic_names_and_types(self):calls.append('topics');return topics
            def get_node_names_and_namespaces(self):calls.append('nodes');return []
            def get_publishers_info_by_topic(self, name):calls.append(('publishers',name));return endpoints
        fake.create_node = lambda *a,**k:Node()
        fake.spin_once = lambda *a,**k:calls.append('spin')
        out=io.StringIO();error=None
        with patch.dict(sys.modules,{'rclpy':fake}), patch.dict(os.environ,{'ROS_DOMAIN_ID':'1','ROS_DISTRO':'jazzy','ROBOT_NAME':'robot_1'}), patch('time.monotonic',side_effect=[0.,.2,1.2]),contextlib.redirect_stdout(out):
            try:exec(compile(SOURCE.read_text(),str(SOURCE),'exec'),{})
            except ValueError as exc:error=exc
        return calls,out.getvalue(),error

    def test_observed_topic_bound_stops_without_retry(self):
        calls,output,error=self.run_fake([(f'/fixture/{i}',['std_msgs/msg/String']) for i in range(257)])
        self.assertEqual(str(error),'TOPIC_BOUND')
        self.assertEqual(calls.count('topics'),1)
        self.assertNotIn('nodes',calls)
        self.assertFalse(any(isinstance(x,tuple) for x in calls))
        self.assertEqual(calls[-2:],['destroy','shutdown'])
        self.assertEqual(len(output.splitlines()),1)

    def test_boundary_preserved_and_metadata_is_jsonl(self):
        calls,output,error=self.run_fake([(f'/fixture/{i}',['std_msgs/msg/String']) for i in range(256)])
        self.assertIsNone(error)
        rows=[json.loads(x) for x in output.splitlines()]
        self.assertEqual(rows[0]['diagnostic_environment']['ROS_DOMAIN_ID'],'1')
        self.assertEqual(len(rows[1]['topics']),256)
        # A successful prepared probe emits two JSON records, not one JSON object.
        with self.assertRaises(json.JSONDecodeError):json.loads(output)
        self.assertEqual(calls[-2:],['destroy','shutdown'])

    def test_genuine_endpoint_bound_still_fatal(self):
        ep=SimpleNamespace(node_name='fixture',node_namespace='/',topic_type='rosgraph_msgs/msg/Clock',endpoint_gid=None)
        calls,output,error=self.run_fake([('/clock',['rosgraph_msgs/msg/Clock'])],[ep]*9)
        self.assertEqual(str(error),'ENDPOINT_BOUND')
        self.assertEqual(calls.count(('publishers','/clock')),1)
        self.assertEqual(calls[-2:],['destroy','shutdown'])

    def test_no_telemetry_or_control_surface(self):
        import ast
        tree=ast.parse(SOURCE.read_text())
        methods={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        self.assertFalse(methods & {'create_subscription','create_publisher','create_client','set_parameters'})


if __name__=='__main__':unittest.main()
