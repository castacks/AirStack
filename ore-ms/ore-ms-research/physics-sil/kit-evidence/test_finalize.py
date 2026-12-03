from contextlib import redirect_stdout
from hashlib import sha256
from io import StringIO
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import finalize


class EvidenceTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(self.enterContext(TemporaryDirectory()))
        self.stage = self.root / "stage.usda"
        self.stage.write_bytes(b"authored-stage test fixture")
        self.stage_hash = sha256(self.stage.read_bytes()).hexdigest()
        self.args = SimpleNamespace(mode="--smoke", run_id="fixture", approval="test", output=self.root)
        self.state = {"Status": "exited", "ExitCode": 0, "Pid": 0, "Running": False,
                      "Dead": False, "OOMKilled": False, "Error": ""}
        for side in ("before", "after"):
            (self.root / f"operational-{side}.txt").write_text("operational fixture\n")
        self.stdout = self.enterContext(redirect_stdout(StringIO()))
        self.runtime = Mock(return_value=[0, 25, 5])
        self.app = Mock()
        self.start = Mock(return_value=self.app)
        self.enterContext(patch.dict(sys.modules, {
            "bootstrap": SimpleNamespace(FRESH=self.root, KIT_CONFIG={}, check_runtime=self.runtime,
                                         check_worker=Mock()),
            "isaacsim": SimpleNamespace(SimulationApp=self.start),
        }))
        self.enterContext(patch.object(sys, "path", list(sys.path)))
        self.enterContext(patch.object(sys, "argv", ["finalize.py", "smoke"]))
        self.enterContext(patch.object(finalize.os, "getuid", return_value=1234))
        self.enterContext(patch.object(finalize.os, "getgid", return_value=1234))

    def inspect(self, attach=0, before=f"[13.607s] app ready\n{finalize.STARTED}", after=finalize.SHUTDOWN):
        (self.root / "worker.log").write_text(f"{before}\n{self.stdout.getvalue()}{after}\n")
        (self.root / "container-state.json").write_text(json.dumps(self.state))
        return finalize.host_result(self.root, attach, self.args.mode, self.args.run_id,
                                    self.args.approval, self.stage_hash)

    def test_fully_written_report_precedes_immediate_shutdown(self):
        def immediate_shutdown():
            payload = (self.root / "bootstrap.json").read_bytes()
            report = json.loads(payload)
            self.assertEqual(report["authored_stage"], "PASS")
            self.assertEqual(report["usd_imports"], "PASS")
            self.assertEqual(report["stage_sha256"], self.stage_hash)
            self.assertEqual(self.stdout.getvalue().strip(), finalize.MARKER + sha256(payload).hexdigest())
            raise SystemExit(0)

        self.app.close.side_effect = immediate_shutdown
        with self.assertRaises(SystemExit) as exit_status:
            finalize.worker(self.args)
        self.assertEqual(exit_status.exception.code, 0)
        self.start.assert_called_once_with({})
        self.runtime.assert_called_once_with(self.app)
        self.assertTrue(self.inspect()["accepted"])

    def test_clean_exit_without_report_fails_closed(self):
        result = self.inspect()
        self.assertTrue(result["clean_exit"])
        self.assertFalse(result["worker_gates_match"])
        self.assertFalse(result["accepted"])

    def test_partial_and_altered_reports_are_rejected(self):
        finalize.worker(self.args)
        report = self.root / "bootstrap.json"
        original = report.read_bytes()
        report.write_bytes(original[:-4])
        self.assertFalse(self.inspect()["accepted"])
        altered = json.loads(original)
        altered["usd_version"] = [0, 25, 6]
        report.write_text(json.dumps(altered, sort_keys=True) + "\n")
        self.assertFalse(self.inspect()["accepted"])

    def test_premature_shutdown_cannot_admit_report(self):
        finalize.worker(self.args)
        result = self.inspect(before=f"[13.607s] app ready\n{finalize.STARTED}\n{finalize.SHUTDOWN}", after="")
        self.assertFalse(result["accepted"])
        self.assertIn("between Kit startup and shutdown", result["report_error"])

    def test_buffered_startup_banner_can_follow_the_report_marker(self):
        finalize.worker(self.args)
        banners = f"[17.983s] {finalize.STARTED}\n[18.129s] {finalize.SHUTDOWN}"
        self.assertTrue(self.inspect(before="[13.607s] app ready", after=banners)["accepted"])
        self.assertFalse(self.inspect(before="", after=banners)["accepted"])

    def test_authored_stage_failure_is_preserved_even_when_close_exits_zero(self):
        self.runtime.side_effect = RuntimeError("wrong authored camera pose")
        self.app.close.side_effect = SystemExit(0)
        with self.assertRaises(SystemExit):
            finalize.worker(self.args)
        report = json.loads((self.root / "bootstrap.json").read_text())
        self.assertEqual(report["python_kit"], "PASS")
        self.assertEqual(report["authored_stage"], "NOT_VERIFIED")
        self.assertIn("wrong authored camera pose", report["error"])
        self.assertFalse(self.inspect()["accepted"])

    def test_success_report_cannot_override_failed_process_or_restoration(self):
        finalize.worker(self.args)
        self.assertTrue(self.inspect(attach=1)["worker_gates_match"])
        self.assertFalse(self.inspect(attach=1)["accepted"])
        self.state["Pid"] = 123
        self.assertFalse(self.inspect()["accepted"])
        self.state["Pid"] = 0
        (self.root / "operational-after.txt").write_text("different\n")
        self.assertFalse(self.inspect()["accepted"])

    def test_filesystem_preflight_does_not_start_kit(self):
        self.args.mode = "--preflight"
        finalize.worker(self.args)
        self.start.assert_not_called()
        self.assertTrue(self.inspect(before="", after="")["accepted"])


if __name__ == "__main__":
    unittest.main()
