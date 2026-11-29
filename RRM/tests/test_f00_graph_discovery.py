"""Offline graph-contract regressions; no ROS node, services or control requests."""
import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import f00_sil_observer as observer
import f00_sil_session as session
import test_f00_sil_session as fixtures

class GraphNode:
    def __init__(self,endpoints=None,services=None):
        self.endpoints=endpoints or {};self.services=services or {};self.calls=[]
    def get_publishers_info_by_topic(self,topic):return self.endpoints.get(topic,[])
    def get_service_names_and_types_by_node(self,name,namespace):
        if not namespace.startswith('/'):
            raise RuntimeError("namespace must be absolute, it must lead with a '/'")
        self.calls.append((name,namespace))
        return list(self.services.items())

def endpoint(name='node',namespace='/robot_1',kind='nav_msgs/msg/Odometry'):
    return SimpleNamespace(node_name=name,node_namespace=namespace,topic_type=kind,endpoint_gid=[1]*16)

TOPIC='/robot_1/odometry_conversion/odometry'
KIND='nav_msgs/msg/Odometry'

class GraphDiscoveryTests(unittest.TestCase):
    def test_absolute_and_valid_services(self):
        n=GraphNode({TOPIC:[endpoint(namespace='/robot_1/interface')]},
                    {name:[kind] for name,kind in observer.SERVICES.items()})
        r=observer.graph(n,{TOPIC:KIND})
        self.assertEqual(r['services'],{name:[kind] for name,kind in observer.SERVICES.items()})
        self.assertTrue(r['service_discovery_complete'])
        self.assertIn(('node','/robot_1/interface'),n.calls)
        self.assertEqual(r['publishers'][TOPIC][0]['node_namespace'],'/robot_1/interface')
        self.assertEqual(r['publishers'][TOPIC][0]['gid'],bytes([1]*16).hex())

    def test_root_and_empty_follow_rcl_root_contract(self):
        n=GraphNode({TOPIC:[endpoint('root','/'),endpoint('empty','')]})
        r=observer.graph(n,{TOPIC:KIND})
        self.assertIn(('root','/'),n.calls);self.assertIn(('empty','/'),n.calls)
        empty=r['publishers'][TOPIC][1]
        self.assertEqual(empty['node_namespace'],'')
        self.assertEqual(empty['service_discovery']['query_namespace'],'/')
        self.assertEqual(empty['service_discovery']['reason'],'EMPTY_NAMESPACE_IS_ROOT')

    def test_valid_relative_is_not_malformed_or_silently_rooted(self):
        n=GraphNode({TOPIC:[endpoint(namespace='robot_1/interface')]})
        r=observer.graph(n,{TOPIC:KIND})
        self.assertFalse(r['service_discovery_complete'])
        raw=r['publishers'][TOPIC][0]
        self.assertEqual(raw['node_namespace'],'robot_1/interface')
        self.assertEqual(raw['service_discovery']['reason'],'VALID_RELATIVE_NAMESPACE_UNSUPPORTED_BY_NODE_API')
        self.assertIsNone(raw['service_discovery']['query_namespace'])
        self.assertNotIn(('node','/robot_1/interface'),n.calls)

    def test_exact_bare_dds_pair_reproduces_legacy_failure_and_is_preserved(self):
        bare=endpoint('_CREATED_BY_BARE_DDS_APP_','_CREATED_BY_BARE_DDS_APP_')
        legacy=GraphNode({TOPIC:[bare]})
        with self.assertRaisesRegex(RuntimeError,'namespace must be absolute'):
            legacy.get_service_names_and_types_by_node(bare.node_name,bare.node_namespace)
        n=GraphNode({TOPIC:[bare]});r=observer.graph(n,{TOPIC:KIND})
        self.assertEqual(r['publishers'][TOPIC][0]['node_name'],bare.node_name)
        self.assertEqual(r['publishers'][TOPIC][0]['node_namespace'],bare.node_namespace)
        self.assertEqual(r['unavailable_service_discovery'][0]['reason'],'UNSUPPORTED_NON_ROS_OR_UNKNOWN_IDENTITY')
        self.assertNotIn((bare.node_name,'/'+bare.node_namespace),n.calls)
        self.assertFalse(r['service_discovery_complete'])

    def test_malformed_identities_and_unknown_markers_are_explicit(self):
        for name,namespace,reason in [('','/','MALFORMED_NODE_NAME'),('bad/name','/','MALFORMED_NODE_NAME'),
             ('1bad','/','MALFORMED_NODE_NAME'),(None,'/','MALFORMED_NODE_NAME'),('node',None,'MALFORMED_NAMESPACE'),
             ('node','/a//b','MALFORMED_NAMESPACE'),('node','/a/','MALFORMED_NAMESPACE'),
             ('node','bad space','MALFORMED_NAMESPACE'),('node','/1bad','MALFORMED_NAMESPACE'),
             ('node','/'+('a'*245),'MALFORMED_NAMESPACE'),
             ('_NODE_NAME_UNKNOWN_','/','UNSUPPORTED_NON_ROS_OR_UNKNOWN_IDENTITY')]:
            with self.subTest(name=name,namespace=namespace):
                r=observer.graph(GraphNode({TOPIC:[endpoint(name,namespace)]}),{TOPIC:KIND})
                self.assertEqual(r['unavailable_service_discovery'][0]['reason'],reason)

    def test_genuine_graph_error_for_valid_identity_propagates(self):
        n=GraphNode({TOPIC:[endpoint()]})
        def failure(name,namespace):raise RuntimeError('genuine graph failure')
        n.get_service_names_and_types_by_node=failure
        with self.assertRaisesRegex(RuntimeError,'genuine graph failure'):
            observer.graph(n,{TOPIC:KIND})

    def test_topic_conflict_is_not_suppressed_for_unsupported_identity(self):
        n=GraphNode({TOPIC:[endpoint('_CREATED_BY_BARE_DDS_APP_','_CREATED_BY_BARE_DDS_APP_','wrong/msg/Type')]})
        with self.assertRaisesRegex(ValueError,'TOPIC_TYPE_CONFLICT'):observer.graph(n,{TOPIC:KIND})

    def test_service_conflict_is_not_suppressed(self):
        n=GraphNode(services={'/robot_1/interface/robot_command':['wrong/srv/Type']})
        with self.assertRaisesRegex(ValueError,'SERVICE_TYPE_CONFLICT'):observer.graph(n,{})

    def test_real_query_error_propagates(self):
        n=GraphNode()
        def broken(*args):raise RuntimeError('genuine graph transport failure')
        n.get_service_names_and_types_by_node=broken
        with self.assertRaisesRegex(RuntimeError,'genuine graph transport failure'):observer.graph(n,{})

    def test_per_topic_total_endpoint_and_query_node_bounds(self):
        with self.assertRaisesRegex(ValueError,'ENDPOINT_BOUND'):
            observer.graph(GraphNode({TOPIC:[endpoint() for _ in range(9)]}),{TOPIC:KIND})
        topics={f'/bounded_{i}':KIND for i in range(9)}
        with self.assertRaisesRegex(ValueError,'ENDPOINT_BOUND'):
            observer.graph(GraphNode({t:[endpoint() for _ in range(8)] for t in topics}),topics)
        topics={f'/bounded_{i}':KIND for i in range(15)}
        with self.assertRaisesRegex(ValueError,'NODE_BOUND'):
            observer.graph(GraphNode({t:[endpoint('node_'+str(i))] for i,t in enumerate(topics)}),topics)

    def test_current_captured_endpoints_replay_without_bad_query(self):
        data=json.loads((session.ROOT/'RRM/evidence/F00-SIL-M02-R10/endpoints.stdout.txt').read_text())
        groups={};types={}
        for ep in data['endpoints']:
            groups.setdefault(ep['topic'],[]).append(SimpleNamespace(node_name=ep['node_name'],node_namespace=ep['node_namespace'],
                topic_type=ep['topic_type'],endpoint_gid=bytes.fromhex(ep['gid'])))
            types[ep['topic']]=ep['topic_type']
        n=GraphNode(groups);r=observer.graph(n,types)
        self.assertEqual(len(r['unavailable_service_discovery']),2)
        self.assertLessEqual(len(n.calls),16)
        self.assertTrue(all(ns.startswith('/') for name,ns in n.calls))

    def test_partial_discovery_survives_recorder_and_offline_evaluator(self):
        fixture=fixtures.Integration(methodName='test_default_denial_before_ros_import');fixture.setUp()
        from unittest.mock import patch
        import test_f00_sil_session as fake
        original=fake.FakeNode.get_publishers_info_by_topic
        def publishers(node,topic):
            if topic==TOPIC:return [endpoint('_CREATED_BY_BARE_DDS_APP_','_CREATED_BY_BARE_DDS_APP_')]
            return original(node,topic)
        try:
            with patch.object(fake.FakeNode,'get_publishers_info_by_topic',publishers):directory=fixture.evidence()
            r=session.evaluate(directory)
            self.assertFalse(r['evidence_errors'])
            self.assertFalse(r['graph_discovery']['service_discovery_complete'])
            self.assertEqual(len(r['graph_discovery']['unavailable_service_discovery']),1)
            self.assertTrue(all(x['status']!='PASS' for x in r['requirements']))
        finally:fixture.doCleanups()

if __name__=='__main__':unittest.main()
