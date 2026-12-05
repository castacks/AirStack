"""Static Compose and launch validation plus synthetic containment transitions."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from prepare_stack import REMOVE, prepare
from stop_policy import State, Trial


HERE = Path(__file__).resolve().parent


class TopologyTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.candidate = Path("/root/rrm-r70-candidate")
        self.source = self.candidate / "m04a/stacks/full_default/launch"
        self.output = self.root / "launch"
        self.env = {
            **os.environ,
            "RRM_R72_CANDIDATE": str(self.candidate),
            "RRM_R72_STACK": str(self.output),
            "RRM_R72_SIM_IMAGE": "fixture.invalid/isaac@sha256:" + "1" * 64,
            "RRM_R72_GPU_ID": "GPU-11111111-1111-1111-1111-111111111111",
            "RRM_R72_SCENE_DIR": str(self.root),
        }
        self.compose = ["docker", "compose", "-f", str(HERE / "compose.yaml"), "config", "--format", "json"]

    def test_stack_changes_only_three_includes_and_preserves_wrapper(self):
        prepare(self.source, self.output)
        original = ET.parse(self.source / "stack.launch.xml").getroot()
        proposal = ET.parse(self.output / "stack.launch.xml").getroot()
        original_includes = [el.get("file") for el in original.findall("include")]
        self.assertEqual(
            [el.get("file") for el in proposal.findall("include")],
            [name for name in original_includes if name not in REMOVE],
        )
        self.assertEqual(
            (self.output / "f00_m04b.launch.xml").read_bytes(),
            (self.source / "f00_m04b.launch.xml").read_bytes(),
        )
        independent = ET.parse(HERE / "monitor.launch.xml").getroot()
        self.assertEqual(independent.find("push_ros_namespace").get("namespace"), "robot_1")
        self.assertEqual(independent.find("set_parameter").attrib, {"name": "use_sim_time", "value": "true"})
        self.assertEqual(
            [node.get("file") for node in independent.findall("include")],
            ["$(find-pkg-share drone_safety_monitor)/launch/drone_safety_monitor.launch.xml"],
        )
        with self.assertRaises(FileExistsError):
            prepare(self.source, self.output)

    def test_missing_or_modified_source_refuses_to_create_output(self):
        with self.assertRaises(FileNotFoundError):
            prepare(self.root, self.output)
        (self.root / "stack.launch.xml").write_text("<launch />")
        (self.root / "f00_m04b.launch.xml").write_bytes((self.source / "f00_m04b.launch.xml").read_bytes())
        with self.assertRaisesRegex(ValueError, "identity mismatch"):
            prepare(self.root, self.output)
        self.assertFalse(self.output.exists())

    def test_render_is_held_single_network_and_selects_candidate(self):
        data = json.loads(subprocess.check_output(self.compose, env=self.env))
        self.assertEqual(set(data["services"]), {"robot", "monitor", "simulator"})
        network = data["networks"]["sitl"]
        self.assertIs(network["internal"], True)
        self.assertIs(network.get("enable_ipv6", False), False)
        self.assertEqual(network["driver_opts"]["com.docker.network.bridge.gateway_mode_ipv4"], "isolated")
        for name, service in data["services"].items():
            with self.subTest(service=name):
                self.assertEqual(set(service["networks"]), {"sitl"})
                self.assertEqual(service["environment"]["ROS_DOMAIN_ID"], "1")
                self.assertEqual(service["environment"]["AUTOLAUNCH"], "false")
                self.assertEqual(service["pull_policy"], "never")
                self.assertEqual(service["restart"], "no")
                self.assertIs(service["healthcheck"]["disable"], True)
                self.assertEqual(service["cap_drop"], ["ALL"])
                self.assertIn("no-new-privileges:true", service["security_opt"])
                for key in ("privileged", "ports", "devices", "network_mode", "pid", "ipc", "depends_on"):
                    self.assertFalse(service.get(key), key)
                self.assertEqual(service["command"], ["infinity"] if name == "simulator" else ["hold"])
                for mount in service["volumes"]:
                    self.assertIs(mount["read_only"], True)
                    self.assertIs(mount["bind"]["create_host_path"], False)
        robot = data["services"]["robot"]
        monitor = data["services"]["monitor"]
        sim = data["services"]["simulator"]
        for service, ip in ((robot, "201"), (monitor, "202"), (sim, "200")):
            self.assertEqual(service["networks"]["sitl"]["ipv4_address"], f"172.31.0.{ip}")
        for service in (robot, monitor):
            self.assertEqual(service["runtime"], "runc")
            self.assertNotIn("deploy", service)
            volumes = {m["target"]: m["source"] for m in service["volumes"]}
            self.assertEqual(volumes["/root/AirStack/robot/ros_ws"], str(self.candidate / "robot/ros_ws"))
            self.assertEqual(volumes["/root/AirStack/robot/ros_ws/src/common"], str(self.candidate / "common/ros_packages"))
            self.assertEqual(volumes["/rrm-m04a/install"], str(self.candidate / "m04a/install"))
            self.assertEqual(volumes["/root/AirStack/stacks/full_default/launch"], str(self.output))
        self.assertEqual(robot["environment"]["AIRSTACK_STACK_ENTRY"], "f00_m04b")
        self.assertEqual(robot["environment"]["FCU_URL"], "udp://172.31.0.201:14541@172.31.0.200:14581")
        self.assertEqual(robot["environment"]["TGT_SYSTEM"], "2")
        self.assertEqual(sim["entrypoint"], ["/bin/sleep"])
        devices = sim["deploy"]["resources"]["reservations"]["devices"]
        self.assertEqual(devices, [{"capabilities": ["gpu"], "driver": "nvidia", "device_ids": [self.env["RRM_R72_GPU_ID"]]}])

    def test_required_render_inputs_have_no_fallback(self):
        for key in (
            "RRM_R72_CANDIDATE", "RRM_R72_STACK", "RRM_R72_SIM_IMAGE",
            "RRM_R72_GPU_ID", "RRM_R72_SCENE_DIR",
        ):
            with self.subTest(key=key):
                env = self.env.copy()
                del env[key]
                result = subprocess.run(self.compose, env=env, capture_output=True)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(key.encode(), result.stderr)


class ContainmentTests(unittest.TestCase):
    def starting_trial(self):
        trial = Trial()
        trial.monitor_observed(independent=True, heartbeat_fresh=True)
        trial.release(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
        self.assertIs(trial.state, State.START_CONSUMED)
        return trial

    def test_release_requires_independent_monitor_and_each_admission(self):
        trial = Trial()
        trial.monitor_observed(independent=False, heartbeat_fresh=True)
        trial.release(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
        self.assertIs(trial.state, State.HELD)
        trial.monitor_observed(independent=True, heartbeat_fresh=True)
        checks = dict(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
        for key in checks:
            with self.subTest(key=key):
                trial.release(**{**checks, key: False})
                self.assertIs(trial.state, State.MONITOR_OBSERVED)

    def test_pending_process_is_not_contained_and_monitor_loss_latches(self):
        trial = self.starting_trial()
        trial.begin_stop(now=10, bound=3)
        trial.observe_stop(now=11, monitor_continuous=True, target_matches=True, descendants_absent=False)
        self.assertIs(trial.state, State.STOP_PENDING)
        trial.observe_stop(now=12, monitor_continuous=False, target_matches=True, descendants_absent=True)
        self.assertIs(trial.state, State.CRITICAL_HOLD)
        trial.release(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
        self.assertIs(trial.state, State.CRITICAL_HOLD)

    def test_wrong_epoch_clock_regression_and_late_exit_are_critical(self):
        for now, matches in ((12, False), (9, True), (13, True), (float("nan"), True)):
            with self.subTest(now=now, matches=matches):
                trial = self.starting_trial()
                trial.begin_stop(now=10, bound=3)
                trial.observe_stop(now=now, monitor_continuous=True, target_matches=matches, descendants_absent=True)
                self.assertIs(trial.state, State.CRITICAL_HOLD)

    def test_restoration_requires_new_release_and_fresh_evidence(self):
        trial = self.starting_trial()
        trial.begin_stop(now=10, bound=3)
        trial.observe_stop(now=12, monitor_continuous=True, target_matches=True, descendants_absent=True)
        self.assertIs(trial.state, State.CONTAINED)
        trial.request_restoration(new_pd_release=False, absence_reverified=True, monitor_covered=True)
        self.assertIs(trial.state, State.CONTAINED)
        trial.request_restoration(new_pd_release=True, absence_reverified=True, monitor_covered=True)
        trial.verify_restoration(original_identity=True, fresh_safe_receipts=False)
        self.assertIs(trial.state, State.RESTORATION_REVIEW)
        trial.verify_restoration(original_identity=True, fresh_safe_receipts=True)
        self.assertIs(trial.state, State.RESTORED_OBSERVED)


if __name__ == "__main__":
    unittest.main()
