import ast
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import bootstrap


class BootstrapTests(unittest.TestCase):
    def setUp(self):
        scratch = self.enterContext(TemporaryDirectory())
        self.args = SimpleNamespace(mode="--preflight", output=Path(scratch),
                                    approval="offline-test", run_id="test")
        self.gates = {"filesystem": "FAIL", "python_kit": "NOT_RUN",
                      "native_acquisition": "NOT_RUN", "kit_closed": False}
        self.calls = Mock()
        self.app = self.calls.app
        self.calls.start.return_value = self.app
        self.calls.runtime.return_value = [0, 0]
        self.enterContext(patch.object(bootstrap, "check_worker", self.calls.filesystem))
        self.enterContext(patch.object(bootstrap, "check_runtime", self.calls.runtime))
        self.enterContext(patch.dict(sys.modules, {
            "isaacsim": SimpleNamespace(SimulationApp=self.calls.start),
            "capture": SimpleNamespace(on_native_capture=self.calls.capture),
        }))
        self.enterContext(patch.object(sys, "argv", ["bootstrap.py", "--fake-worker-flag"]))

    def test_worker_preflight_does_not_start_kit_or_capture(self):
        bootstrap.run(self.args, self.gates)
        self.assertEqual(self.gates, {"filesystem": "PASS", "python_kit": "NOT_RUN",
                                     "native_acquisition": "NOT_RUN", "kit_closed": False})
        self.calls.start.assert_not_called()
        self.calls.runtime.assert_not_called()
        self.calls.capture.assert_not_called()
        self.assertFalse((self.args.output / "capture").exists())

    def test_filesystem_failure_stops_before_kit_even_in_capture_mode(self):
        self.args.mode = "--acquire"
        self.calls.filesystem.side_effect = OSError("unreadable input")
        with self.assertRaisesRegex(OSError, "unreadable input"):
            bootstrap.run(self.args, self.gates)
        self.assertEqual(self.gates["filesystem"], "FAIL")
        self.assertEqual(self.gates["python_kit"], "NOT_RUN")
        self.calls.start.assert_not_called()

    def test_kit_startup_failure_leaves_native_unassessed(self):
        self.args.mode = "--acquire"
        self.calls.start.side_effect = RuntimeError("Kit startup failed")
        with self.assertRaisesRegex(RuntimeError, "Kit startup failed"):
            bootstrap.run(self.args, self.gates)
        self.assertEqual(self.gates["filesystem"], "PASS")
        self.assertEqual(self.gates["python_kit"], "FAIL")
        self.assertEqual(self.gates["native_acquisition"], "NOT_RUN")
        self.calls.runtime.assert_not_called()

    def test_post_start_usd_failure_closes_kit_and_stops_capture(self):
        self.args.mode = "--acquire"
        self.calls.runtime.side_effect = ModuleNotFoundError("pxr")
        with self.assertRaisesRegex(ModuleNotFoundError, "pxr"):
            bootstrap.run(self.args, self.gates)
        self.app.close.assert_called_once_with()
        self.assertTrue(self.gates["kit_closed"])
        self.assertEqual(self.gates["python_kit"], "FAIL")
        self.assertEqual(self.gates["native_acquisition"], "NOT_RUN")
        self.calls.capture.assert_not_called()

    def test_smoke_checks_runtime_after_start_and_skips_native(self):
        self.args.mode = "--smoke"
        bootstrap.run(self.args, self.gates)
        self.assertEqual([call[0] for call in self.calls.mock_calls],
                         ["filesystem", "start", "runtime", "app.close"])
        self.calls.runtime.assert_called_once_with(self.app)
        self.assertEqual(sys.argv, ["bootstrap.py"])
        self.assertEqual(self.gates["python_kit"], "PASS")
        self.assertEqual(self.gates["native_acquisition"], "NOT_RUN")
        self.assertFalse((self.args.output / "capture").exists())

    def test_native_failure_is_distinct_from_kit_failure(self):
        self.args.mode = "--acquire"
        self.calls.capture.side_effect = RuntimeError("stale frame")
        with self.assertRaisesRegex(RuntimeError, "stale frame"):
            bootstrap.run(self.args, self.gates)
        self.app.close.assert_called_once_with()
        self.assertEqual(self.gates["python_kit"], "PASS")
        self.assertEqual(self.gates["native_acquisition"], "FAIL")

    def test_acquire_routes_to_frozen_worker_on_same_kit_instance(self):
        self.args.mode = "--acquire"
        bootstrap.run(self.args, self.gates)
        self.assertEqual([call[0] for call in self.calls.mock_calls],
                         ["filesystem", "start", "runtime", "capture", "app.close"])
        output = self.args.output / "capture"
        self.calls.capture.assert_called_once_with(self.app, output, self.args.approval, self.args.run_id)
        self.assertEqual((output / "stage.usda").read_bytes(), (bootstrap.FRESH / "stage.usda").read_bytes())
        self.assertEqual(self.gates["native_acquisition"], "THREE_SLOTS_ADMITTED")

    def test_kit_configuration_matches_frozen_capture(self):
        tree = ast.parse((bootstrap.FRESH / "capture.py").read_text())
        frozen, = (ast.literal_eval(node.args[0]) for node in ast.walk(tree)
                   if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                   and node.func.id == "SimulationApp")
        self.assertEqual(bootstrap.KIT_CONFIG, frozen)


if __name__ == "__main__":
    unittest.main()
