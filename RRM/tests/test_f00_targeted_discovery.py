"""Offline targeted discovery; unrelated global graph must never be queried."""
import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import f00_targeted_discovery as target
T='/robot_1/odometry_conversion/odometry';K='nav_msgs/msg/Odometry'
OWNER=('robot_interface','/robot_1/interface',('/robot_1/interface/robot_command','airstack_msgs/srv/RobotCommand'))
class Gone(Exception):pass
class Node:
    def __init__(self):
        self.unrelated={f'/unrelated/{i}':['std_msgs/msg/String'] for i in range(10000)}
        self.endpoints=[SimpleNamespace(node_name='odometry_conversion',node_namespace='/robot_1/odometry_conversion',topic_type=K,endpoint_gid=bytes(range(24)))];self.calls=[];self.services=[]
    def get_topic_names_and_types(self):raise AssertionError('GLOBAL_GRAPH_FORBIDDEN')
    def get_node_names_and_namespaces(self):raise AssertionError('GLOBAL_NODES_FORBIDDEN')
    def count_publishers(self,t):self.calls.append(('count',t));return len(self.endpoints)
    def get_publishers_info_by_topic(self,t):self.calls.append(('publishers',t));return self.endpoints
    def get_service_names_and_types_by_node(self,n,ns):self.calls.append(('services',n,ns));return self.services

class TargetedTests(unittest.TestCase):
    def test_large_unrelated_graph_exact_required_only(self):
        n=Node();r=target.discover(n,{T:K});self.assertEqual(len(n.unrelated),10000)
        self.assertEqual(n.calls,[('count',T),('publishers',T)])
        self.assertEqual(r['topics'][0]['status'],'OBSERVED_ENDPOINTS')
    def test_missing_and_duplicates_explicit(self):
        n=Node();n.endpoints=[];self.assertEqual(target.discover(n,{T:K})['topics'][0]['status'],'NOT_OBSERVED_IN_SNAPSHOT')
        n=Node();n.endpoints*=2;r=target.discover(n,{T:K});self.assertTrue(r['topics'][0]['publishers'][1]['duplicate_metadata'])
    def test_retained_runtime_16byte_gid_and_24byte_gid(self):
        import json
        evidence=Path(__file__).resolve().parents[1]/'evidence/F00-SIL-M02-R10/endpoints.stdout.txt'
        retained=json.loads(evidence.read_text())['endpoints']
        self.assertTrue(retained)
        for gid in (bytes.fromhex(retained[0]['gid']),bytes(range(24))):
            n=Node();n.endpoints[0].endpoint_gid=gid
            result=target.discover(n,{T:K})
            self.assertEqual(result['topics'][0]['publishers'][0]['gid'],gid.hex())
        self.assertEqual(len(bytes.fromhex(retained[0]['gid'])),16)

    def test_replay_retained_exact_runtime_endpoints_without_graph(self):
        root=Path(__file__).resolve().parents[1]
        retained=json.loads((root/'evidence/F00-SIL-M02-R10/endpoints.stdout.txt').read_text())['endpoints']
        bindings=json.loads((root/'engineering/F00-SIL-M02-R18/bindings.json').read_text())['topics']
        class Replay(Node):
            def entries(self,t):
                return [SimpleNamespace(node_name=x['node_name'],node_namespace=x['node_namespace'],topic_type=x['topic_type'],endpoint_gid=bytes.fromhex(x['gid'])) for x in retained if x['topic']==t]
            def count_publishers(self,t):return len(self.entries(t))
            def get_publishers_info_by_topic(self,t):return self.entries(t)
        r=target.discover(Replay(),bindings)
        self.assertEqual(len(r['topics']),20)
        self.assertTrue(any(t['publishers'] for t in r['topics']))
        self.assertTrue(all(t['status']=='OBSERVED_ENDPOINTS' for t in r['topics']))

    def test_type_conflict_hard(self):
        n=Node();n.endpoints[0].topic_type='bad/msg/Other'
        with self.assertRaisesRegex(ValueError,'TYPE_CONFLICT'):target.discover(n,{T:K})
    def test_count_bound_before_endpoint_query(self):
        n=Node();n.endpoints*=9
        with self.assertRaisesRegex(ValueError,'COUNT_BOUND'):target.discover(n,{T:K})
        self.assertEqual(n.calls,[('count',T)])
    def test_raced_oversize_rejected(self):
        n=Node();n.count_publishers=lambda t:0;n.endpoints*=9
        with self.assertRaisesRegex(ValueError,'ENDPOINT_BOUND'):target.discover(n,{T:K})
    def test_disappearing_endpoints_and_optional_gid(self):
        n=Node();n.count_publishers=lambda t:1;n.endpoints=[]
        r=target.discover(n,{T:K});self.assertTrue(r['topics'][0]['count_changed_during_query'])
        n=Node();n.endpoints[0].endpoint_gid=None
        self.assertIsNone(target.discover(n,{T:K})['topics'][0]['publishers'][0]['gid'])
    def test_malformed_identity_and_gid(self):
        for key,value in [('node_name',None),('node_namespace','x'*256),('endpoint_gid',[256]*24),('endpoint_gid',b'')]:
            n=Node();setattr(n.endpoints[0],key,value)
            with self.subTest(key=key),self.assertRaises(ValueError):target.discover(n,{T:K})
    def test_missing_node_race_preserves_query(self):
        n=Node()
        def gone(*a):raise Gone('node vanished')
        n.get_service_names_and_types_by_node=gone
        r=target.discover(n,{T:K},[OWNER],missing_node_error=Gone)
        self.assertEqual(r['services'][0]['node_name'],OWNER[0]);self.assertEqual(r['services'][0]['status'],'NODE_NOT_AVAILABLE')
        self.assertEqual(r['services'][0]['query'],'get_service_names_and_types_by_node')
    def test_valid_and_missing_service(self):
        n=Node();self.assertEqual(target.discover(n,{T:K},[OWNER])['services'][0]['status'],'NOT_OBSERVED_IN_NODE_SNAPSHOT')
        n.services=[(OWNER[2][0],[OWNER[2][1]])]
        self.assertEqual(target.discover(n,{T:K},[OWNER])['services'][0]['status'],'OBSERVED_SERVICE_METADATA')
    def test_malformed_oversized_service_and_genuine_errors(self):
        for services in ([(OWNER[2][0],['bad/srv/Type'])], [('bad',[])], [('x',)]*33):
            n=Node();n.services=services
            with self.assertRaises(ValueError):target.discover(n,{T:K},[OWNER])
        n=Node()
        def fail(*a):raise RuntimeError('DDS_ERROR')
        n.get_service_names_and_types_by_node=fail
        with self.assertRaisesRegex(RuntimeError,'DDS_ERROR'):target.discover(n,{T:K},[OWNER],missing_node_error=Gone)
    def test_total_and_topic_limits(self):
        n=Node();n.endpoints*=8
        with self.assertRaisesRegex(ValueError,'COUNT_BOUND'):target.discover(n,{f'/topic_{i}':K for i in range(9)})
        with self.assertRaisesRegex(ValueError,'TOPIC_BOUND'):target.discover(n,{f'/topic_{i}':K for i in range(257)})
    def test_deadline(self):
        with self.assertRaisesRegex(ValueError,'DEADLINE'):target.discover(Node(),{T:K},deadline=0)
    def test_parser_rejects_oversize_malformed_and_jsonl(self):
        for raw in (b' '*65537,b'{}',b'{}\n{}',b'[]',b'{',b'['*17+b']'*17,b'{"schema":1,"schema":2}'):
            with self.assertRaises((ValueError,json.JSONDecodeError)):target.parse_result(raw)
        r=target.discover(Node(),{T:K});self.assertEqual(target.parse_result(json.dumps(r).encode()),r)

if __name__=='__main__':unittest.main()
