"""Exercise release refusal paths without importing the CUDA solver."""
from contextlib import redirect_stderr
from datetime import datetime, timedelta, timezone
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import launch
from guards import Abort, sha


class EntryTest(unittest.TestCase):
    def test_production_manifest_contract(self):
        plan = launch.production_plan()
        self.assertEqual(plan["frame_count"],1201)
        self.assertEqual(plan["frame_paths"],[f"frame{i:04d}.pt" for i in range(1201)])
        self.assertEqual(plan["checkpoint_indices"], [0,200,400,600,800,1000,1200])
        self.assertEqual(plan["target_rule"], "t0 + 0.05*j*T_ref")

    def test_exec_requires_explicit_release(self):
        with patch.object(launch,"execute") as execute, redirect_stderr(StringIO()) as out:
            with self.assertRaises(SystemExit) as stop:
                launch.main(["--execute"])
            self.assertEqual(stop.exception.code,2)
            self.assertIn("PD release file and approved digest required",out.getvalue())
            execute.assert_not_called()

    def test_hash_and_scheduler_refusal(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = root/"release.json"
            expires = (datetime.now(timezone.utc)+timedelta(hours=1)).isoformat()
            record=dict(schema="T76-PD-release-v1",decision="AUTHORIZE_T76_ONE_ATTEMPT",
                        authority="Program Director",expires_utc=expires,workflow="airstack-dev-372",
                        workflow_uuid="workflow-id",device_uuid="GPU-device",
                        archive_remote="ore_ms:ore-ms/ore-ms-research/T76-attempt1",evidence={})
            path.write_text(json.dumps(record))
            with self.assertRaisesRegex(Abort,"SHA-256 mismatch"):
                launch.release_gate(path,"0"*64)
            with self.assertRaisesRegex(Abort,"incomplete release"):
                launch.release_gate(path,sha(path))
            for gate in launch.EVIDENCE:
                item=root/gate
                item.write_text(json.dumps(dict(gate=gate,disposition="PASS")))
                record["evidence"][gate]=dict(path=item.name,sha256=sha(item))
            path.write_text(json.dumps(record))
            with self.assertRaisesRegex(Abort,"scheduler exclusivity"):
                launch.release_gate(path,sha(path))

    def test_compute_binding_refusal(self):
        with patch.object(launch,"command",side_effect=["GPU-device, 48000\n","123\n"]):
            with self.assertRaisesRegex(Abort,"unexpected GPU"):
                launch.gpu("GPU-device",own_pid=456)

    def test_live_preflight_refuses_measured_pressure(self):
        workflow = dict(status="RUNNING",uuid="workflow-id",exec_timeout=86_400,
                        start_time=datetime.now(timezone.utc).isoformat(),
                        groups=[dict(tasks=[dict(pod_name=launch.socket.gethostname())])])
        evidence = dict(limit=48*2**30,current=38*2**30,potentially_clean_cache=30*2**30,
                        full_avg10=41.95)
        with patch.object(launch,"command",return_value=json.dumps(workflow)), \
             patch.object(launch,"gpu",return_value=40*2**30), \
             patch.object(launch,"memory",return_value=evidence):
            with self.assertRaisesRegex(Abort,"cgroup memory budget or pressure"):
                launch.live_gate("osmo",dict(workflow="airstack-dev-372",workflow_uuid="workflow-id",
                                             device_uuid="GPU-device"),
                                 dict(working_set_headroom_bytes=8*2**30))

    def test_scheduler_exception_is_bound_to_current_allocation(self):
        deadline = (datetime.now(timezone.utc)+timedelta(hours=20)).isoformat()
        release = dict(workflow="airstack-dev-372",
                       workflow_uuid="cceca84f4f1b49468db9916bef230210",
                       device_uuid="GPU-17194e29-090d-757c-9af0-2b3687c5fee8",
                       workflow_deadline_utc=deadline)
        evidence = dict(disposition="PD_EXCEPTION", exclusive=False, api_status=403,
                        scope="scheduler_exclusivity_evidence_only", authority="Program Director",
                        requires_workflow_gpu_and_no_competitors=True,
                        valid_until=deadline, uuid=release["device_uuid"],
                        workflow_uuid=release["workflow_uuid"])
        launch.scheduler_gate(evidence, release)
        for change in (dict(exclusive=True), dict(api_status=200), dict(scope="all_evidence"),
                       dict(requires_workflow_gpu_and_no_competitors=False),
                       dict(valid_until=(datetime.now(timezone.utc)+timedelta(hours=14)).isoformat())):
            with self.subTest(change=change), self.assertRaises(Abort):
                launch.scheduler_gate(evidence | change, release)
        with self.assertRaises(Abort):
            launch.scheduler_gate(evidence, release | dict(workflow="airstack-dev-373"))
        with self.assertRaises(Abort):
            launch.scheduler_gate(evidence, release | dict(workflow_deadline_utc="2026-12-15T01:00:00Z"))

    def test_exception_live_guard_requires_requested_gpu(self):
        now = datetime.now(timezone.utc).replace(microsecond=0)
        deadline = (now+timedelta(hours=24)).isoformat()
        workflow = dict(status="RUNNING",uuid="workflow-id",exec_timeout=86400,
                        start_time=now.isoformat(),groups=[
                            dict(tasks=[dict(pod_name=launch.socket.gethostname())])])
        release = dict(workflow="airstack-dev-372",workflow_uuid="workflow-id",
                       device_uuid="GPU-device",workflow_deadline_utc=deadline,
                       archive_remote="ore_ms:ore-ms/ore-ms-research/T76-test")
        spec = """
workflow:
  groups:
  - tasks:
    - name: workspace
      resource: workspace-gpu
      environment:
        SSH_PUB_KEY: [MASKED] unquoted-key-data
  resources:
    workspace-gpu:
      gpu: 1
      platform: rtxpro5000
"""
        sample = dict(limit=48*2**30,current=24*2**30,potentially_clean_cache=0,full_avg10=0.)
        scheduler = dict(disposition="PD_EXCEPTION")
        with patch.object(launch,"gpu",return_value=40*2**30), \
             patch.object(launch,"memory",return_value=sample), \
             patch.object(launch,"command",side_effect=[json.dumps(workflow),spec,
                                                        '{"free":200000000000}',""]):
            launch.live_gate("osmo",release,dict(working_set_headroom_bytes=2**30),scheduler)
        with patch.object(launch,"command",side_effect=[json.dumps(workflow),spec.replace("gpu: 1","gpu: 2")]):
            with self.assertRaisesRegex(Abort,"workspace GPU request changed"):
                launch.live_gate("osmo",release,dict(working_set_headroom_bytes=2**30),scheduler)

    def test_failure_prefix_retains_spinup_rows_without_checkpoint(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            for n in range(1,4):
                (root/f"step{n:04}.json").write_text(json.dumps(
                    dict(diagnostic=dict(step=n),opportunity=None)))
            (root/"step0004.json.partial").write_text("incomplete")
            self.assertEqual(launch.committed_prefix(root),
                             (3,["step0001.json","step0002.json","step0003.json"]))
