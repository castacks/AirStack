"""Release preparation and single-attempt authorization refusal checks."""
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from launch_t78 import main
from release_gate import (HTTP_403_RECEIPT, LATEST_ENTRY_372, LEASE_372, WORKFLOW_372,
                          WORKFLOW_372_UUID, authorization, no_competing_gpu_processes)
from guards import Abort, sha

DEVICE="GPU-17194e29-090d-757c-9af0-2b3687c5fee8"


class ReleaseTests(unittest.TestCase):
    def setUp(self):
        tmp=tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.manifest=self.write("preparation.json",{"execution_authorized":False})
        valid_until=(datetime.now(timezone.utc)+timedelta(hours=16)).isoformat()
        self.release=dict(schema="T78-PD-release-v1",decision="AUTHORIZE_T78_ONE_ATTEMPT",
                          authority="Program Director",preparation_sha256=sha(self.manifest),
                          workflow="fixture",workflow_uuid="fixture-uuid",device_uuid=DEVICE,
                          expires_utc=valid_until,scheduler={})
        self.scheduler=dict(disposition="PASS",exclusive=True,workflow_uuid="fixture-uuid",
                            uuid=DEVICE,device_model="RTX PRO 5000 Blackwell",valid_until=valid_until)

    def write(self,name,value):
        path=self.root/name
        path.write_text(json.dumps(value))
        return path

    def test_preparation_cannot_enter_execution(self):
        with patch("launch_t78.preparation",return_value={"execution_authorized":False}), patch(
                "launch_t78.preflight") as preflight, patch("launch_t78.execute") as execute:
            with self.assertRaises(SystemExit) as raised:
                main(["--execute"])
        self.assertEqual(raised.exception.code,2)
        preflight.assert_not_called()
        execute.assert_not_called()

    def test_scheduler_attestation_is_release_bound(self):
        path=self.write("pd.json",self.release)
        with patch("release_gate.checked",return_value=self.write("scheduler.json",self.scheduler)):
            self.assertEqual(authorization(path,sha(path),self.manifest),(self.release,self.scheduler))
            self.manifest.write_text("{}")
            with self.assertRaisesRegex(Abort,"invalid or expired"):
                authorization(path,sha(path),self.manifest)

    def test_t76_waiver_and_unbound_gpu_refused(self):
        path=self.write("pd.json",self.release)
        for replacement in ({"disposition":"PD_EXCEPTION","exclusive":False},{"uuid":"GPU-other"}):
            scheduler=self.write("scheduler.json",self.scheduler|replacement)
            with patch("release_gate.checked",return_value=scheduler), self.assertRaisesRegex(
                    Abort,"scheduler (UUID attribution|exception absent or out of scope)"):
                authorization(path,sha(path),self.manifest)

    def test_exact_pd_exception_preserves_unverified_status(self):
        moment=datetime(2026,12,14,23,30,tzinfo=timezone.utc)
        release=self.release|dict(workflow=WORKFLOW_372,workflow_uuid=WORKFLOW_372_UUID,
                                  workflow_deadline_utc=LEASE_372,expires_utc=LATEST_ENTRY_372)
        record=self.scheduler|dict(schema="T78-scheduler-exception-v1",authority="Program Director",
                    scope="T78_scheduler_exclusivity_verification_only",disposition="PD_EXCEPTION",
                    exclusive=False,api_status=403,requires_workflow_gpu_and_no_competitors=True,
                    workflow_uuid=WORKFLOW_372_UUID,valid_until=LEASE_372,historical_http_403=HTTP_403_RECEIPT)
        path=self.write("pd.json",release)
        with patch("release_gate.time.time",return_value=moment.timestamp()), patch(
                "release_gate.datetime") as clock, patch("release_gate.checked") as checked:
            clock.now.return_value=moment
            checked.return_value=self.write("scheduler.json",record)
            approved,checked_record=authorization(path,sha(path),self.manifest)
            self.assertEqual(approved,release)
            self.assertIs(checked_record["exclusive"],False)
            for change in ({"exclusive":True},{"api_status":200},{"schema":"T76"},
                           {"historical_http_403":{}},{"requires_workflow_gpu_and_no_competitors":False}):
                checked.return_value=self.write("scheduler.json",record|change)
                with self.assertRaisesRegex(Abort,"out of scope"):
                    authorization(path,sha(path),self.manifest)
            checked.return_value=self.write("scheduler.json",record)
            path=self.write("pd.json",release|{"workflow":"airstack-dev-another"})
            with self.assertRaisesRegex(Abort,"out of scope"):
                authorization(path,sha(path),self.manifest)

    def test_graphics_only_client_refused(self):
        xml="<nvidia_smi_log><gpu><uuid>"+DEVICE+"</uuid><processes>{}</processes></gpu></nvidia_smi_log>"
        client="<process_info><pid>42</pid><type>G</type></process_info>"
        with patch("release_gate.command",return_value=xml.format("")):
            no_competing_gpu_processes(DEVICE)
        with patch("release_gate.command",return_value=xml.format(client)), self.assertRaisesRegex(
                Abort,"competing GPU"):
            no_competing_gpu_processes(DEVICE)
