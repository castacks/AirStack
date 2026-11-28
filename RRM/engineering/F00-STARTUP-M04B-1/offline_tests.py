import ast
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import types
import unittest
from unittest.mock import patch

from capture import Records,marker
import launch_observed


class Qualification(unittest.TestCase):
    def test_bounded_records_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'r';w=Records(p,500)
            with self.assertRaises(ValueError):w.put('oversize',{'x':'x'*1000})
            w.close()
            self.assertEqual(len(p.read_text().splitlines()),1)
            with self.assertRaises(FileExistsError):Records(p)

    def test_storage_failure_is_not_silently_accepted(self):
        with tempfile.TemporaryDirectory() as d:
            w=Records(Path(d)/'r')
            original=w.file
            w.file=types.SimpleNamespace(write=lambda raw: (_ for _ in ()).throw(OSError('fixture disk failure')))
            with self.assertRaises(OSError):w.put('message',{})
            self.assertEqual(w.count,1)
            w.file=original;w.close()

    def test_nonfinite_payload_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            w=Records(Path(d)/'r')
            with self.assertRaises(ValueError):w.put('bad',{'x':float('nan')})
            w.close()

    def test_launch_observer_failure_does_not_stop_graph(self):
        from launch import LaunchContext
        from launch.actions import ExecuteProcess
        from launch.events.process import ProcessStarted
        with tempfile.TemporaryDirectory() as d:
            out=Path(d);writer,handlers=launch_observed.install_observers(out)
            event=ProcessStarted(action=ExecuteProcess(cmd=['fixture-not-executed']),name='fixture',cmd=['fixture-not-executed'],cwd=None,env=None,pid=123)
            with patch.object(launch_observed,'process_event',side_effect=OSError('fixture storage failure')):
                self.assertEqual(handlers[0].event_handler.handle(event,LaunchContext()),[])
            self.assertTrue((out/'observer-error.json').exists());writer.close()

    def test_unverified_release_denied_before_any_launch(self):
        with tempfile.TemporaryDirectory() as d:
            for release in [{},{'authorize_execution':True},{'authorize_execution':True,'workflow_id':'UNVERIFIED'}]:
                with self.assertRaises(ValueError):launch_observed.verify_release(release,Path(d))
                self.assertFalse((Path(d)/'single-trial-consumed.json').exists())

    def test_duplicate_trial_lock_is_not_reusable(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'single-trial-consumed.json';marker(p,{'release':'fixture only'})
            with self.assertRaises(FileExistsError):marker(p,{'release':'second attempt'})
            self.assertEqual(json.loads(p.read_text())['release'],'fixture only')

    def test_observer_has_no_actuation_service_or_goal_api(self):
        source=Path(__file__).with_name('record_ros.py').read_text();tree=ast.parse(source)
        calls={n.func.attr for n in ast.walk(tree) if isinstance(n,ast.Call) and isinstance(n.func,ast.Attribute)}
        self.assertFalse(calls & {'create_publisher','create_client','create_service','publish','call_async','send_goal_async','cancel_goal_async'})
        self.assertIn('create_subscription',calls)

    def test_210_supervisor_is_only_cap_extension(self):
        root=Path(__file__).resolve().parents[2]
        old=(root/'scripts/m02a_owned_client.py').read_text()
        new=Path(__file__).with_name('owned_client_210.py').read_text()
        self.assertEqual(new,old.replace('not 0 < deadline <= 12','not 0 < deadline <= 210'))

    def test_trial_runner_has_no_action_without_release(self):
        import run_trial
        with tempfile.TemporaryDirectory() as d,patch.object(run_trial,'command') as command:
            out=Path(d)/'must-not-create'
            with self.assertRaises(ValueError):run_trial.execute({'authorize_execution':False},out)
            command.assert_not_called();self.assertFalse(out.exists())

    def test_delivery_path_traversal_is_rejected(self):
        import delivery,tarfile,io
        with tempfile.TemporaryDirectory() as d:
            archive=Path(d)/'bad.tar.gz'
            with tarfile.open(archive,'w:gz') as tar:
                item=tarfile.TarInfo('../escape');item.size=1;tar.addfile(item,io.BytesIO(b'x'))
            with self.assertRaises(ValueError):delivery.extract(archive,Path(d)/'new')
            self.assertFalse((Path(d)/'new').exists())


if __name__=='__main__':unittest.main(verbosity=2)
