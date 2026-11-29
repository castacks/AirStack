"""Two-channel initial-state preflight; fake ROS only."""
import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import sys
from types import ModuleType,SimpleNamespace
import unittest
from unittest.mock import patch
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'RRM/scripts'))
from f00_sil_observer import unsafe,callback_metadata
spec=importlib.util.spec_from_file_location('state_child',ROOT/'RRM/engineering/F00-SIL-M02-R19/current_state_child.py')
child=importlib.util.module_from_spec(spec);spec.loader.exec_module(child)
child.unsafe=unsafe;child.callback_metadata=callback_metadata

class StateTests(unittest.TestCase):
    def invoke(self,events):
        callbacks={};cleanup=[];ticks=[0.]
        class Node:
            def create_subscription(self,kind,topic,callback,qos):callbacks[topic]=callback;return object()
            def destroy_node(self):cleanup.append('destroy')
        fake=ModuleType('rclpy');fake.init=lambda **k:None;fake.shutdown=lambda:cleanup.append('shutdown');fake.create_node=lambda *a,**k:Node()
        def spin(*a,**k):
            ticks[0]+=.1
            if events:
                topic,payload=events.pop(0);callbacks[topic](payload,{'source_timestamp':123,'received_timestamp':456})
            else:ticks[0]+=8
        fake.spin_once=spin
        mods={'rclpy':fake,'rclpy.qos':SimpleNamespace(qos_profile_sensor_data=object()),'mavros_msgs':ModuleType('mavros_msgs'),'mavros_msgs.msg':SimpleNamespace(State=object,ExtendedState=object),'rosidl_runtime_py':ModuleType('rosidl_runtime_py'),'rosidl_runtime_py.convert':SimpleNamespace(message_to_ordereddict=lambda m:m)}
        out=io.StringIO()
        with patch.dict(sys.modules,mods),patch.dict(os.environ,ROS_DOMAIN_ID='1',ROBOT_NAME='robot_1'),patch.object(child.time,'monotonic',side_effect=lambda:ticks[0]),contextlib.redirect_stdout(out):
            try:rc=child.current_state()
            finally:self.assertEqual(cleanup,['destroy','shutdown'])
        return rc,json.loads(out.getvalue())
    def pair(self,armed=False,landed=1):return [('/robot_1/interface/mavros/state',{'connected':True,'armed':armed}),('/robot_1/interface/mavros/extended_state',{'landed_state':landed})]
    def test_safe_pair_no_admission(self):
        rc,r=self.invoke(self.pair());self.assertEqual(rc,0);self.assertFalse(r['full_sil_admitted']);self.assertEqual(r['stationarity'],'UNVERIFIED');self.assertEqual(len(r['messages']),2)
        self.assertEqual(r['messages'][0]['metadata']['middleware_source_ns'],123)
    def test_armed_stops_immediately(self):
        rc,r=self.invoke(self.pair(armed=True));self.assertEqual(rc,10);self.assertEqual(len(r['messages']),1);self.assertIn('ARMED_OR_DISCONNECTED',r['stop_reasons'])
    def test_non_ground_and_unknown(self):
        for landed in (0,2,3,4):
            rc,r=self.invoke(self.pair(landed=landed));self.assertEqual(rc,10)
    def test_missing_state(self):
        rc,r=self.invoke([]);self.assertEqual(rc,11);self.assertEqual(len(r['missing_topics']),2)
    def test_malformed_and_oversized_fail(self):
        for pair in ([('/robot_1/interface/mavros/state',{'armed':1,'connected':True})],[('/robot_1/interface/mavros/state',{'armed':False,'connected':True,'large':'x'*4096})]):
            with self.assertRaises(ValueError):self.invoke(pair)
    def test_only_two_initial_state_subscriptions_no_control(self):
        import ast
        tree=ast.parse((ROOT/'RRM/engineering/F00-SIL-M02-R19/current_state_child.py').read_text());calls={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        self.assertFalse(calls & {'create_client','create_publisher','call_async','set_parameters'})

if __name__=='__main__':unittest.main()
