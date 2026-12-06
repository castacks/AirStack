"""Run the generated launch's handoff actions with synthetic watcher and children."""
import importlib.util
import os
from pathlib import Path
import sys
import tempfile
from time import monotonic

from launch import LaunchDescription, LaunchService
from launch.actions import EmitEvent, ExecuteProcess, TimerAction
from launch.events import Shutdown
from launch.launch_context import LaunchContext

import interlock


def main(case, launch_file):
    with tempfile.TemporaryDirectory() as directory:
        os.environ["RRM_R74_EPISODE_DIR"] = directory
        events = Path(directory) / "events"

        def mark(name):
            with events.open("a") as stream:
                stream.write(name + "\n")

        class SyntheticWatcher:
            def __init__(self):
                self.watch = self
                self.reason = "synthetic_loss"
                self.start = monotonic()
                mark("watcher")
                self.ready = False

            def sample(self):
                elapsed = monotonic() - self.start
                if case == "terminated" and elapsed > 0.08:
                    raise RuntimeError("watcher terminated")
                if case in {"stale", "unsafe"} and elapsed > 0.08:
                    return "STOP_REQUIRED"
                if case in {"missing", "missing_monitor"}:
                    return "STOP_REQUIRED" if elapsed > 0.23 else "PRE_OPERATIONAL"
                if case == "loss_during_gate" and elapsed > 0.22:
                    return "STOP_REQUIRED"
                if case == "loss_after_native" and elapsed > 0.56:
                    return "STOP_REQUIRED"
                if elapsed < 0.12:
                    return "PRE_OPERATIONAL"
                if not self.ready:
                    self.ready = True
                    mark("health")
                return "HEALTH_OBSERVED"

            def close(self):
                mark("closed")

        spec = importlib.util.spec_from_file_location("derived_interface", launch_file)
        launch = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(launch)
        instances = []
        real = interlock.Interlock

        class BoundInterlock(real):
            def __init__(self, gate, native):
                super().__init__(gate, native, watcher_factory=SyntheticWatcher)
                instances.append(self)

            def actions(self):
                self.registered = super().actions()
                return self.registered

        interlock.Interlock = BoundInterlock

        def node(**options):
            executable = options["executable"]
            role = {"wait_for_mavros.py": "m04a", "robot_interface_node": "native"}.get(executable)
            if role is None:
                return ExecuteProcess(cmd=["/bin/false"])
            delay = 0.23 if role == "m04a" else 0.35
            return ExecuteProcess(cmd=[sys.executable, "-c",
                "import sys,time; f=open(sys.argv[1],'a'); f.write(sys.argv[2]+'\\n');"
                "f.close(); time.sleep(float(sys.argv[3]))", str(events), role, str(delay)])

        launch.Node = node
        context = LaunchContext()
        context.launch_configurations.update(
            interface_defer_until_mavros_ready="true",
            interface_startup_dependency_timeout_s="1",
        )
        actions = launch.launch_setup(context)
        assert len(instances) == 1
        episode = instances[0]
        # Include only the interlock actions returned by the generated operational
        # launch. The other actions include the real MAVROS launch and never run.
        selected = actions[1:5]
        assert selected == episode.registered
        service = LaunchService()
        service.include_launch_description(LaunchDescription(selected + [
            TimerAction(period=0.9, actions=[EmitEvent(event=Shutdown(reason="fixture bound"))])
        ]))
        assert service.run() == 0
        found = events.read_text().splitlines()
        expected = ["watcher"]
        if case in {"delayed", "loss_during_gate", "loss_after_native"}:
            expected += ["health", "m04a"]
        if case in {"delayed", "loss_after_native"}:
            expected += ["native"]
        assert found == expected + ["closed"], found
        assert episode.stopped
        assert episode.gate_exit(type("Exit", (), {"returncode": 0})(), None) == []
        try:
            launch.launch_setup(context)
        except FileExistsError:
            pass
        else:
            raise AssertionError("existing episode was re-admitted")
        context.launch_configurations["interface_defer_until_mavros_ready"] = "false"
        try:
            launch.launch_setup(context)
        except ValueError as error:
            assert "requires M04A deferral" in str(error)
        else:
            raise AssertionError("uninterlocked path available")
        print(case, found, "replay refused")


if __name__ == "__main__":
    main(*sys.argv[1:])
