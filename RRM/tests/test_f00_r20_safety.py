"""R20 isolated fake-ROS sampling and safety-stop regression."""
import contextlib
import copy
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
import f00_sil_observer as original
spec=importlib.util.spec_from_file_location('r20',ROOT/'RRM/engineering/F00-SIL-M02-R20/safety_sample_child.py')
child=importlib.util.module_from_spec(spec);spec.loader.exec_module(child)
child.TOPICS=original.TOPICS;child.unsafe=original.unsafe;child.callback_metadata=original.callback_metadata

class SafetyTests(unittest.TestCase):
    def invoke(self,mode,events):
        callbacks={};qoses={};cleanup=[];ticks=[0.]
        class Node:
            def create_subscription(self,kind,topic,callback,qos):callbacks[topic]=callback;qoses[topic]=qos;return object()
            def destroy_node(self):cleanup.append('destroy')
        fake=ModuleType('rclpy');fake.init=lambda **k:None;fake.shutdown=lambda:cleanup.append('shutdown');fake.create_node=lambda *a,**k:Node()
        def spin(*a,**k):
            ticks[0]+=.1
            if events:
                topic,payload=events.pop(0);callbacks[topic](payload,{'source_timestamp':123,'received_timestamp':456})
            else:ticks[0]+=8
        fake.spin_once=spin
        qos=SimpleNamespace(QoSProfile=lambda **k:k,ReliabilityPolicy=SimpleNamespace(RELIABLE='reliable'),DurabilityPolicy=SimpleNamespace(TRANSIENT_LOCAL='transient'),qos_profile_sensor_data='sensor')
        mods={'rclpy':fake,'rclpy.qos':qos,'rosidl_runtime_py':ModuleType('rosidl_runtime_py'),'rosidl_runtime_py.utilities':SimpleNamespace(get_message=lambda k:k),'rosidl_runtime_py.convert':SimpleNamespace(message_to_ordereddict=lambda m:m)}
        out=io.StringIO()
        with patch.dict(sys.modules,mods),patch.dict(os.environ,ROS_DOMAIN_ID='1',ROBOT_NAME='robot_1'),patch.object(child.time,'monotonic',side_effect=lambda:ticks[0]),contextlib.redirect_stdout(out):
            try:rc=child.sample(mode)
            finally:self.assertEqual(cleanup,['destroy','shutdown'])
        return rc,json.loads(out.getvalue()),qoses
    def safe_events(self):
        events=[]
        for t,k in original.TOPICS.items():
            if k=='nav_msgs/msg/Odometry' or t=='/clock':continue
            if k=='std_msgs/msg/Bool':data={'data':False}
            elif k=='std_msgs/msg/String':data={'data':'STARTUP_DEADLINE' if t.endswith('actuation_status') else 'fixture'}
            elif k=='mavros_msgs/msg/State':data={'connected':True,'armed':False}
            elif k=='mavros_msgs/msg/ExtendedState':data={'landed_state':1}
            else:data={'status_list':[]}
            events.append((t,data))
        return events
    def test_safe13channels_false_readiness_not_forced(self):
        rc,r,qos=self.invoke('safety',self.safe_events());self.assertEqual(rc,0);self.assertEqual(len(r['counts']),13);self.assertFalse(r['full_sil_admitted'])
        self.assertFalse(r['first']['/robot_1/interface/actuation_ready']['message']['data'])
        self.assertEqual(qos['/robot_1/tasks/land/_action/status']['durability'],'transient')
    def test_active_pending_canceling_task_stops(self):
        for status in (1,2,3):
            rc,r,qos=self.invoke('safety',[('/robot_1/tasks/land/_action/status',{'status_list':[{'status':status}]})])
            self.assertEqual(rc,10);self.assertEqual(r['stop_reasons'],['ACTIVE_OR_PENDING_GOAL'])
    def test_fault_escalation_stop(self):
        for suffix in ('state_estimate_timed_out','pause_escalation_required'):
            rc,r,qos=self.invoke('safety',[('/robot_1/behavior/drone_safety_monitor/'+suffix,{'data':True})]);self.assertEqual(rc,10);self.assertEqual(r['stop_reasons'],['SAFETY_FAULT_INDICATOR'])
    def test_armed_disconnected_and_notground_stops(self):
        for t,d in [('/robot_1/interface/mavros/state',{'connected':True,'armed':True}),('/robot_1/interface/mavros/state',{'connected':False,'armed':False}),('/robot_1/interface/mavros/extended_state',{'landed_state':0})]:
            rc,r,qos=self.invoke('safety',[(t,d)]);self.assertEqual(rc,10)
    def test_missing_not_marked_verified(self):
        rc,r,q=self.invoke('safety',[]);self.assertEqual(rc,0);self.assertEqual(len(r['missing_topics']),13)
    def test_repeated_messages_first_latest_counts(self):
        t='/robot_1/interface/actuation_status'
        rc,r,q=self.invoke('safety',[(t,{'data':'one'}),(t,{'data':'two'})]);self.assertEqual(r['counts'][t],2);self.assertEqual(r['first'][t]['message']['data'],'one');self.assertEqual(r['last'][t]['message']['data'],'two')
    def test_malformed_and_output_limits(self):
        for t,d in [('/robot_1/interface/actuation_ready',{'data':1}),('/robot_1/tasks/land/_action/status',{'status_list':[{'status':0}]*33}),('/robot_1/interface/actuation_status',{'data':'x'*4096})]:
            with self.assertRaises(ValueError):self.invoke('safety',[(t,d)])
    def test_exact_r13_motion_stop_not_relaxed(self):
        rows=[json.loads(x) for x in (ROOT/'RRM/evidence/F00-SIL-M02-R13/telemetry.jsonl').read_text().splitlines()];m=next(x['data'] for x in rows if x['kind']=='message')
        rc,r,q=self.invoke('odometry',[(m['topic'],m['message'])]);self.assertEqual(rc,10);self.assertEqual(r['stop_reasons'],['MOTION_UNRESOLVED']);self.assertEqual(len(r['counts']),1)
    def test_nonfinite_odometry_fails_integrity(self):
        d=dict(pose={'pose':{'position':dict(x=0.,y=0.,z=0.)}},twist={'twist':{'linear':dict(x=float('nan'),y=0.,z=0.)}})
        with self.assertRaises(ValueError):self.invoke('odometry',[('/robot_1/interface/mavros/local_position/odom',d)])
    def test_no_control_api(self):
        import ast
        tree=ast.parse((ROOT/'RRM/engineering/F00-SIL-M02-R20/safety_sample_child.py').read_text());names={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        self.assertFalse(names & {'create_client','create_publisher','call_async','set_parameters'})

if __name__=='__main__':unittest.main()
