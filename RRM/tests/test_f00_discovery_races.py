"""Offline graph races/worker isolation tests; fake ROS and own threads only."""
import json
from pathlib import Path
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import f00_sil_observer as observer
import f00_sil_session as session
import test_f00_sil_session as fixtures
import test_f00_graph_discovery as graph_fixtures

class NodeNameNonExistentError(RuntimeError):pass

class DiscoveryRaceTests(unittest.TestCase):
    def test_typed_disappearing_node_retains_original_identity_exception_query(self):
        node=graph_fixtures.GraphNode({graph_fixtures.TOPIC:[graph_fixtures.endpoint('vanished','')]})
        calls=[]
        def services(name,namespace):
            calls.append((name,namespace))
            if name=='vanished':raise NodeNameNonExistentError('gone during discovery')
            return [(name,[kind]) for name,kind in observer.SERVICES.items()]
        node.get_service_names_and_types_by_node=services
        r=observer.graph(node,{graph_fixtures.TOPIC:graph_fixtures.KIND},missing_node_error=NodeNameNonExistentError)
        self.assertFalse(r['service_discovery_complete'])
        issue=next(x for x in r['unavailable_service_discovery'] if x['reason']=='NODE_NOT_AVAILABLE')
        self.assertEqual(issue['node_name'],'vanished');self.assertEqual(issue['node_namespace'],'/')
        self.assertEqual(issue['original_endpoint_identities'][0]['node_namespace'],'')
        self.assertEqual(issue['query'],'get_service_names_and_types_by_node')
        self.assertEqual(issue['exception_type'],__name__+'.NodeNameNonExistentError')
        self.assertEqual(issue['exception_message'],'gone during discovery')
        self.assertEqual(calls.count(('vanished','/')),1)
        self.assertEqual(r['services'],{n:[k] for n,k in observer.SERVICES.items()})

    def test_same_named_or_generic_exception_is_not_suppressed(self):
        impostor=type('NodeNameNonExistentError',(RuntimeError,),{})
        for error in (RuntimeError('failure'),impostor('different class')):
            node=graph_fixtures.GraphNode()
            def fail(*args):raise error
            node.get_service_names_and_types_by_node=fail
            with self.subTest(error=type(error)),self.assertRaises(type(error)):
                observer.graph(node,{},missing_node_error=NodeNameNonExistentError)

    def test_race_does_not_hide_type_conflict_or_endpoint_limit(self):
        node=graph_fixtures.GraphNode({graph_fixtures.TOPIC:[graph_fixtures.endpoint(kind='wrong/msg/Type')]})
        with self.assertRaisesRegex(ValueError,'TOPIC_TYPE_CONFLICT'):
            observer.graph(node,{graph_fixtures.TOPIC:graph_fixtures.KIND},missing_node_error=NodeNameNonExistentError)
        node=graph_fixtures.GraphNode({graph_fixtures.TOPIC:[graph_fixtures.endpoint() for _ in range(9)]})
        with self.assertRaisesRegex(ValueError,'ENDPOINT_BOUND'):
            observer.graph(node,{graph_fixtures.TOPIC:graph_fixtures.KIND},missing_node_error=NodeNameNonExistentError)

    def test_discovery_budget_and_cancellation_are_explicit_no_retry(self):
        node=graph_fixtures.GraphNode()
        for kwargs in ({'deadline':0},{'cancelled':lambda:True}):
            r=observer.graph(node,{'/clock':'rosgraph_msgs/msg/Clock'},**kwargs)
            self.assertFalse(r['service_discovery_complete'])
            self.assertEqual(r['queried_nodes'],[])
            self.assertTrue(r['discovery_limitations'])
        self.assertEqual(node.calls,[])

    def test_worker_is_independent_single_shot_and_one_result(self):
        node=graph_fixtures.GraphNode();threads=[]
        def services(*args):threads.append(threading.current_thread().name);return []
        node.get_service_names_and_types_by_node=services
        worker=observer.DiscoveryWorker(node,{},NodeNameNonExistentError)
        self.assertTrue(worker.done.wait(1))
        worker.finish();result=worker.poll()
        self.assertTrue(result['service_discovery_complete'])
        self.assertTrue(all(t=='rrm_one_shot_discovery' for t in threads))
        self.assertIsNone(worker.poll());self.assertFalse(worker.thread.is_alive())

    def test_critical_worker_error_is_rethrown_to_recorder_thread(self):
        node=graph_fixtures.GraphNode()
        def fail(*args):raise ValueError('SERVICE_TYPE_CONFLICT:fixture')
        node.get_service_names_and_types_by_node=fail
        worker=observer.DiscoveryWorker(node,{},NodeNameNonExistentError)
        self.assertTrue(worker.done.wait(1));worker.finish()
        with self.assertRaisesRegex(ValueError,'SERVICE_TYPE_CONFLICT'):worker.poll()

    def test_blocked_native_call_never_blocks_poll_and_cleanup_failure_explicit(self):
        entered=threading.Event();release=threading.Event()
        node=graph_fixtures.GraphNode()
        def blocked(*args):entered.set();release.wait(2);return []
        node.get_service_names_and_types_by_node=blocked
        worker=observer.DiscoveryWorker(node,{},NodeNameNonExistentError)
        try:
            self.assertTrue(entered.wait(1))
            started=time.monotonic();self.assertIsNone(worker.poll())
            self.assertLess(time.monotonic()-started,.1)
            with self.assertRaisesRegex(RuntimeError,'DISCOVERY_WORKER_NOT_TERMINATED'):worker.finish()
        finally:
            release.set();worker.thread.join(1)
        self.assertFalse(worker.thread.is_alive())
        self.assertFalse(worker.poll()['service_discovery_complete'])

    def fixture(self):
        fake=fixtures.Integration(methodName='test_default_denial_before_ros_import');fake.setUp()
        self.addCleanup(fake.doCleanups)
        return fake

    def missing_services(self,name,namespace):
        # Use exact exception class injected into this fake installed rclpy.node.
        raise sys.modules['rclpy.node'].NodeNameNonExistentError('fixture disappeared')

    def test_telemetry_continues_full_eight_seconds_after_graph_race(self):
        fake=self.fixture()
        events=[('/clock',{'clock':{'sec':i,'nanosec':0}}) for i in range(32)]
        with patch.object(fixtures.FakeNode,'get_service_names_and_types_by_node',self.missing_services):
            code,rows,node=fake.run_observer(fixtures.config(fake.root/'continued'),events,metadata={})
        self.assertEqual(code,0)
        graph=next(r for r in rows if r['kind']=='graph')
        end=rows[-1]
        self.assertEqual(end['kind'],'observation_end');self.assertEqual(end['data']['elapsed_s'],8)
        self.assertEqual(end['data']['counts']['/clock'],32)
        self.assertFalse(graph['data']['service_discovery_complete'])
        self.assertTrue(any(r['kind']=='message' and r['sequence']>graph['sequence'] for r in rows))
        self.assertFalse(end['data']['stop_reasons']);self.assertTrue(node.destroyed)

    def test_safety_after_noncritical_graph_race_still_stops(self):
        fake=self.fixture()
        events=[('/clock',{'clock':{'sec':i,'nanosec':0}}) for i in range(6)]
        events.append(('/robot_1/interface/mavros/state',{'connected':True,'armed':True}))
        with patch.object(fixtures.FakeNode,'get_service_names_and_types_by_node',self.missing_services):
            code,rows,_=fake.run_observer(fixtures.config(fake.root/'armed-after-race'),events,metadata={})
        self.assertEqual(code,10)
        self.assertEqual(rows[-1]['data']['stop_reasons'],['ARMED_OR_DISCONNECTED'])
        self.assertLess(rows[-1]['data']['elapsed_s'],8)

    def test_race_does_not_hide_corrupt_payload_or_output_failure(self):
        fake=self.fixture()
        for name,event,error in [('corrupt',('/robot_1/interface/mavros/state',{'connected':True}),KeyError),
               ('overflow',('/robot_1/interface/actuation_status',{'data':'x'*140000}),ValueError)]:
            events=[('/clock',{'clock':{'sec':i,'nanosec':0}}) for i in range(6)]+[event]
            with self.subTest(name=name),patch.object(fixtures.FakeNode,'get_service_names_and_types_by_node',self.missing_services):
                with self.assertRaises(error):fake.run_observer(fixtures.config(fake.root/name),events,metadata={})

    def test_evaluator_retains_race_and_never_verifies_missing_services(self):
        fake=self.fixture()
        with patch.object(fixtures.FakeNode,'get_service_names_and_types_by_node',self.missing_services):directory=fake.evidence()
        result=session.evaluate(directory)
        self.assertFalse(result['evidence_errors'])
        self.assertFalse(result['graph_discovery']['service_discovery_complete'])
        self.assertTrue(all(v=='NOT TESTED' for v in result['services'].values()))
        self.assertEqual(result['graph_discovery']['unavailable_service_discovery'][0]['reason'],'NODE_NOT_AVAILABLE')
        self.assertTrue(all(r['status']!='PASS' for r in result['requirements']))

if __name__=='__main__':unittest.main()
