"""Exercise the generated ROS launch and byte-identical M04A wrapper with inert children."""
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
from time import monotonic, sleep, time_ns
import xml.etree.ElementTree as ET

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, IncludeLaunchDescription, SetLaunchConfiguration, TimerAction
from launch.events import Shutdown
from launch.launch_description_sources import AnyLaunchDescriptionSource

from release import Fingerprint, LAUNCH, Release, digest, encoded
import stage_interlock
from test_release import DECISION, keypair, synthetic_envelope


def authorize(directory):
    """Synthetic issuer process used only by this fixture."""
    deadline = monotonic() + 2
    while monotonic() < deadline:
        if (directory / "stage-c-ready.json").exists():
            break
        sleep(0.01)
    else:
        raise RuntimeError("fixture issuer did not see health")
    epoch = json.loads((directory / "stage-c-episode.json").read_text())
    now = time_ns()
    payload = {
        "decision": DECISION, "episode": epoch["episode"], "configuration": epoch["configuration"],
        "issued_unix_ns": now, "expires_unix_ns": now + 4_000_000_000,
    }
    envelope = synthetic_envelope(directory, directory / "private.pem", payload)
    staging = directory / "synthetic-publication"
    staging.write_bytes(envelope)
    with (directory / "events").open("a") as stream:
        stream.write("synthetic-pd\n")
    os.link(staging, directory / "inbox/stage-d.json")


def run(case):
    with tempfile.TemporaryDirectory() as temp:
        directory = Path(temp)
        os.environ["RRM_R74_EPISODE_DIR"] = temp
        events = directory / "events"
        events.touch()
        private, public = keypair(directory)
        inbox = directory / "inbox"
        inbox.mkdir()
        watched = directory / "watched"
        watched.write_bytes(b"fixture config")
        manifest = directory / "fingerprint.json"
        manifest.write_bytes(encoded({str(watched): digest(watched.read_bytes())}))
        fingerprint = Fingerprint(digest(manifest.read_bytes()), manifest, {watched})

        def mark(event):
            with events.open("a") as stream:
                stream.write(event + "\n")

        class SyntheticWatcher:
            def __init__(self):
                self.watch = self
                self.reason = "synthetic_dependency_loss"
                self.started = monotonic()
                self.ready = False
                mark("watcher")

            def sample(self):
                if case == "loss" and "m04a" in events.read_text().splitlines():
                    return "STOP_REQUIRED"
                if monotonic() - self.started < 0.12:
                    return "PRE_OPERATIONAL"
                if not self.ready:
                    mark("healthy")
                    (directory / "health").touch()
                    self.ready = True
                return "HEALTH_OBSERVED"

            def close(self):
                mark("closed")

        instances = []
        real = stage_interlock.StageInterlock
        class BoundInterlock(real):
            def __init__(self, gate, native):
                super().__init__(
                    gate, native, watcher_factory=SyntheticWatcher,
                    release_factory=lambda *a: Release(*a, key=public),
                    fingerprint=fingerprint, inbox=inbox / "stage-d.json",
                )
                instances.append(self)

        stage_interlock.StageInterlock = BoundInterlock
        stage_c = ET.parse(LAUNCH / "f00_m04b.launch.xml")
        interface = stage_c.find("include")
        assert interface.get("file") == str(LAUNCH / "interface_r81.launch.py")
        params = [SetLaunchConfiguration(a.get("name"), a.get("value")) for a in interface.findall("arg")]
        spec = importlib.util.spec_from_file_location("r81_fixture_interface", interface.get("file"))
        derived = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(derived)

        def inert(role, duration=0):
            return ExecuteProcess(cmd=[sys.executable, "-c",
                "import sys,time; f=open(sys.argv[1],'a'); f.write(sys.argv[2]+'\\n');"
                "f.close(); time.sleep(float(sys.argv[3]))", str(events), role, str(duration)])

        def symbolic_node(**options):
            mapping = {"wait_for_mavros.py": ("m04a", 0.25),
                       "robot_interface_node": ("native", 0),
                       "odometry_conversion": ("odometry", 0)}
            return inert(*mapping[options["executable"]])

        derived.Node = symbolic_node
        derived.GroupAction = lambda _: inert("mavros")
        actions = params + derived.generate_launch_description().entities[3:]
        if case == "direct":
            actions = [IncludeLaunchDescription(
                AnyLaunchDescriptionSource(str(LAUNCH / "m04a_release.launch.xml"))
            )]
        if case == "early":
            actions.append(TimerAction(period=0.25, actions=[IncludeLaunchDescription(
                AnyLaunchDescriptionSource(str(LAUNCH / "m04a_release.launch.xml"))
            )]))
        actions.append(TimerAction(period=1.25, actions=[EmitEvent(event=Shutdown(reason="fixture time limit"))]))
        issuer = None
        if case in {"signed", "loss"}:
            issuer = subprocess.Popen([sys.executable, "-B", __file__, "issuer", temp])
        service = LaunchService()
        service.include_launch_description(LaunchDescription(actions))
        result = service.run()
        if issuer:
            assert issuer.wait(timeout=4) == 0
        found = events.read_text().splitlines()
        if case in {"direct", "early"}:
            assert result != 0 and "m04a" not in found and "native" not in found, (result, found)
        else:
            assert result == 0
        if case in {"signed", "loss"}:
            assert found.count("m04a") == 1 and found.count("native") == (case == "signed"), found
            assert found.index("watcher") < found.index("healthy") < found.index("synthetic-pd") < found.index("m04a")
            assert (directory / "stage-d-consumed.json").exists()
            assert instances[0].take_gate(None) == []
        if case == "held":
            assert "healthy" in found and "m04a" not in found and "native" not in found, found
            assert not (directory / "stage-d-consumed.json").exists()
        if instances:
            # Simulate a fresh launch process while retaining its episode disk.
            stage_interlock._active = None
            try:
                BoundInterlock(inert("never"), inert("never"))
            except FileExistsError:
                pass
            else:
                raise AssertionError("episode replay was accepted")
        print(case, found, "result", result, flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "issuer":
        authorize(Path(sys.argv[2]))
    else:
        run(sys.argv[1])
