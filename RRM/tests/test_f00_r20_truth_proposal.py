"""Existing truth recorder tested with pure fake physics, no simulator imports."""
import importlib.util
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
ROOT=Path(__file__).resolve().parents[2]
SOURCE=ROOT/'simulation/isaac-sim/launch_scripts/physical_truth.py'
spec=importlib.util.spec_from_file_location('r20_truth',SOURCE)
truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)

class TruthProposalTests(unittest.TestCase):
    def vehicle(self):
        calls=[]
        class Physics:
            def get_rigid_body(self,path):calls.append(('body',path));return 'fake-body'
            def get_rigid_body_pose(self,body):calls.append(('pose',body));return SimpleNamespace(p=SimpleNamespace(x=0.,y=0.,z=0.),r=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))
            def get_rigid_body_linear_velocity(self,body):calls.append(('linear',body));return SimpleNamespace(x=0.,y=0.,z=0.)
            def get_rigid_body_angular_velocity(self,body):calls.append(('angular',body));return SimpleNamespace(x=0.,y=0.,z=0.)
        return SimpleNamespace(get_dc_interface=lambda:Physics(),state=SimpleNamespace(position=[0.,0.,0.],attitude=[0.,0.,0.,1.]),_backends=[]),calls
    def test_body_record_uses_getters_only(self):
        v,calls=self.vehicle();r=truth.body_record(v,'/World/base_link')
        self.assertEqual([x[0] for x in calls],['body','pose','linear','angular'])
        self.assertEqual(calls[0][1],'/World/base_link/body')
        self.assertEqual(r['rigid_body_linear_velocity_m_s'],[0.,0.,0.])
    def test_no_request_no_record(self):
        with tempfile.TemporaryDirectory() as directory:
            v,calls=self.vehicle();c=truth.PhysicalTruthCapture(directory,max_bytes=3*1024*1024,max_duration_s=8,max_records=128)
            c.sample(0.,{'/World/base_link':v},now=1000.)
            self.assertEqual(c.records,0);self.assertEqual(c.reason,'request_absent');self.assertEqual(calls,[])
    def test_duration_and_record_caps(self):
        for maximum,elapsed,reason in ((128,8.,'duration_limit'),(1,.2,'record_limit')):
            with self.subTest(reason=reason),tempfile.TemporaryDirectory() as directory:
                path=Path(directory);(path/'capture.json').write_text(json.dumps({'capture_id':'OFFLINE_FIXTURE','enabled':True}))
                v,calls=self.vehicle();c=truth.PhysicalTruthCapture(path,max_bytes=3*1024*1024,max_duration_s=8,max_records=maximum)
                c.sample(0.,{'/World/base_link':v},now=1000.)
                self.assertEqual(c.records,1)
                c.sample(elapsed,{'/World/base_link':v},now=1000.+elapsed)
                self.assertEqual(c.reason,reason);self.assertIsNone(c.file);self.assertEqual(c.records,1)
                r=json.loads((path/'OFFLINE_FIXTURE.jsonl').read_text());self.assertEqual(r['vehicle_path'],'/World/base_link')
    def test_byte_cap_withholds_oversized_record(self):
        with tempfile.TemporaryDirectory() as directory:
            path=Path(directory);(path/'capture.json').write_text(json.dumps({'capture_id':'OFFLINE_FIXTURE','enabled':True}))
            v,calls=self.vehicle();c=truth.PhysicalTruthCapture(path,max_bytes=1,max_duration_s=8,max_records=128)
            c.sample(0.,{'/World/base_link':v},now=1000.)
            self.assertEqual(c.records,0);self.assertEqual(c.reason,'byte_limit');self.assertEqual((path/'OFFLINE_FIXTURE.jsonl').stat().st_size,0)

if __name__=='__main__':unittest.main()
