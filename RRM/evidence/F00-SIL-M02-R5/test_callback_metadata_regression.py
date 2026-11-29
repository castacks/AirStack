"""Offline reproduction of R5 observer failure; fake ROS only, no retry/runtime call.
Run: python3 -B -m unittest discover -s RRM/evidence/F00-SIL-M02-R5 -p test_callback_metadata_regression.py -v
"""
import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[3]
spec=importlib.util.spec_from_file_location('r2_fake_tests',ROOT/'RRM/tests/test_f00_sil_session.py')
fixture=importlib.util.module_from_spec(spec)
spec.loader.exec_module(fixture)

class CallbackMetadataRegression(unittest.TestCase):
    def test_dictionary_info_reproduces_failure_and_flushes_identity_only(self):
        fake=fixture.Integration(methodName='test_default_denial_before_ros_import')
        fake.setUp()
        original=fixture.SimpleNamespace
        def namespace(**kwargs):
            if 'publisher_gid' in kwargs:
                return dict(kwargs)
            return original(**kwargs)
        try:
            cfg=fixture.config(fake.root/'r5-reproduction')
            events=[('/robot_1/interface/mavros/state',{'connected':True,'armed':False})]
            with patch.object(fixture,'SimpleNamespace',side_effect=namespace):
                with self.assertRaisesRegex(AttributeError,"'dict' object has no attribute 'publisher_gid'"):
                    fake.run_observer(cfg,events)
            rows=[json.loads(line) for line in (Path(cfg['output'])/'telemetry.jsonl').read_text().splitlines()]
            self.assertEqual([r['kind'] for r in rows],['capture_start','observer_identity'])
            self.assertNotIn('rclpy',sys.modules)
        finally:
            fake.doCleanups()

if __name__=='__main__':unittest.main()
