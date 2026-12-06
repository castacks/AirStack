"""Stage C inhibit around the existing R74 watcher and native exit callback."""
import os
from pathlib import Path
from uuid import uuid4

from launch.actions import IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import AnyLaunchDescriptionSource

from interlock import Interlock, Watcher
from release import Fingerprint, LAUNCH, Release, State, TERMINAL

_active = None


class StageInterlock(Interlock):
    def __init__(self, gate, native, *, watcher_factory=Watcher, release_factory=Release,
                 fingerprint=None, inbox=Path("/rrm/r81-inbox/stage-d.json")):
        global _active
        if _active is not None:
            raise RuntimeError("an R81 interlock already owns this launch")
        super().__init__(gate, native, watcher_factory=watcher_factory)
        self.release = release_factory(
            Path(os.environ["RRM_R74_EPISODE_DIR"]), inbox, uuid4().hex,
            fingerprint or Fingerprint(os.environ["RRM_R81_CONFIG_SHA256"]),
        )
        self.wrapper_issued = False
        _active = self
        self.log.info(f"R81 HELD episode={self.release.episode} configuration={self.release.fingerprint.expected}")

    def stop(self, reason):
        if hasattr(self, "release"):
            self.release.abort(reason)
        super().stop(reason)

    def poll(self, _context):
        before = self.release.state
        ready = self.healthy()
        self.release.observe(ready)
        actions = []
        if self.release.offer():
            self.log.info(f"R81 STAGE_D_RELEASED authorization_sha256={self.release.approval}")
            if self.release.consume(self.healthy()) and self.healthy() and self.release.current():
                self.wrapper_issued = True
                self.log.info("R81 CONSUMED; admitting sealed M04A wrapper once")
                actions.append(IncludeLaunchDescription(
                    AnyLaunchDescriptionSource(str(LAUNCH / "m04a_release.launch.xml"))
                ))
        if self.release.state in TERMINAL:
            self.stop(f"R81 {self.release.state.value}: {self.release.reason}")
        elif self.release.state is State.CONSUMED and not self.native_issued and not self.release.current():
            self.stop(f"R81 {self.release.state.value}: {self.release.reason}")
        elif before is State.HELD and self.release.state is State.STAGE_C_READY:
            self.log.info("R81 STAGE_C_READY; M04A and native remain inhibited")
        if not self.stopped:
            actions.append(TimerAction(period=0.05, actions=[OpaqueFunction(function=self.poll)]))
        return actions

    def take_gate(self, context):
        if self.gate_issued or self.stopped or not self.wrapper_issued:
            return []
        if (context.launch_configurations.get("interface_defer_until_mavros_ready") != "true"
                or context.launch_configurations.get("interface_startup_dependency_timeout_s") != "180.0"
                or not self.release.current(verify_files=True)
                or not self.healthy() or not self.release.current()):
            self.stop("release wrapper context or admission evidence invalid")
            return []
        self.gate_issued = True
        self.log.info("R81 sealed wrapper and fresh evidence verified; starting M04A gate once")
        return [self.gate]

    def gate_exit(self, event, context):
        if self.stopped or not self.gate_issued or self.native_issued:
            return []
        if not self.release.current(verify_files=True):
            self.stop("Stage D authorization invalid at native admission")
            return []
        actions = super().gate_exit(event, context)
        if actions and not self.release.current():
            self.stop("Stage D authorization expired after the final health check")
            return []
        return actions


def take_gate(context):
    """D-only launch entry; a direct or early include has no usable ticket."""
    if _active is None or not _active.wrapper_issued:
        raise RuntimeError("R81 denies direct or premature M04A wrapper execution")
    return _active.take_gate(context)
