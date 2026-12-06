"""Offline R82 containment plan and evidence policy. Has no production actuator."""
from dataclasses import dataclass
from pathlib import Path
import re

from release import durable_record


ROBOT = "sha256:445a1f62e4e098552651ed86ca4d6db233b12053d69fb1648211de3136e2b625"
SIMULATOR = "sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf"
IMAGES = {"robot": ROBOT, "monitor": ROBOT, "simulator": SIMULATOR}


@dataclass(frozen=True)
class Generation:
    role: str
    container: str
    start: str
    cgroup: str
    image: str


@dataclass(frozen=True)
class Context:
    workflow: str
    daemon: str
    configuration: str
    project: str
    generations: tuple


class Journal:
    """One exclusive, fsynced file per observation, in the outside recorder dir."""
    def __init__(self, directory, context, episode):
        self.directory = Path(directory)
        self.binding = {
            "workflow": context.workflow, "daemon": context.daemon,
            "configuration": context.configuration, "project": context.project,
            "episode": episode,
        }
        self.sequence = 0

    def __call__(self, event, now, **data):
        self.sequence += 1
        durable_record(self.directory / f"{self.sequence:06d}.json",
                       {"kind": event, "monotonic_ns": now, **self.binding, **data})


class Plan:
    def __init__(self, context, inbox, episode_dir, record, *, monitor_gap_ns):
        if type(monitor_gap_ns) is not int or monitor_gap_ns <= 0:
            raise ValueError("approved monitor freshness bound required")
        self.context = context
        self.monitor = next(x for x in context.generations if x.role == "monitor")
        self.inbox, self.episode_dir = Path(inbox), Path(episode_dir)
        self.record = record
        self.monitor_gap = monitor_gap_ns
        self.last_evidence = self.last_beat = self.deadline = None
        self.absence_at = None
        self.ack = set()
        self.targets = set()
        self.state = "HELD"
        self.reason = "episode held"

    def veto(self):
        # This is the existing R81 abort contract. No signature or release is emitted.
        try:
            durable_record(self.inbox / "abort", {"source": "R82 containment or monitor loss"})
        except FileExistsError:
            if not (self.inbox / "abort").is_file():
                raise

    def emit(self, kind, now, **data):
        try:
            self.record(kind, now, **data)
            return True
        except OSError:
            self.fail("RECORDER_FAILED")
            return False

    def fail(self, reason):
        first = self.state != "CRITICAL_HOLD"
        if first:
            self.state, self.reason = "CRITICAL_HOLD", reason
        try:
            self.veto()
        except OSError:
            self.reason += "; VETO_UNCONFIRMED"
        if first and self.last_evidence is not None:
            try:
                self.record("critical_hold", self.last_evidence, reason=self.reason, restoration=False)
            except OSError:
                pass  # The durable veto is independent of recorder success.

    def check_time(self, now):
        if type(now) is not int or (self.last_evidence is not None and now < self.last_evidence):
            self.fail("INVALID_MONOTONIC_TIME")
            return False
        self.last_evidence = now
        return True

    def coverage(self, now, generation=None):
        if not self.check_time(now) or self.state == "CRITICAL_HOLD":
            return False
        if generation is not None and generation != self.monitor:
            self.fail("MONITOR_GENERATION_CHANGED")
            return False
        if self.last_beat is not None and now - self.last_beat >= self.monitor_gap:
            self.fail("MONITOR_HEARTBEAT_GAP")
            return False
        if generation is not None:
            if not self.emit("monitor_heartbeat", now, container=generation.container,
                             generation=generation.start):
                return False
            self.last_beat = now
            if self.state == "STOP_PENDING" and self.absence_at is not None:
                self.complete(now)
        return self.last_beat is not None

    def dependencies(self, now, *, healthy):
        if (not healthy and self.state in {"DEPENDENCIES_OBSERVED", "STOP_PENDING"}):
            # Dependency loss during an ordered stop is expected. It supplies
            # no normal-release evidence and never clears the existing veto.
            if self.state != "STOP_PENDING":
                self.fail("DEPENDENCY_HEALTH_LOST")
            return False
        if not self.coverage(now) or self.state not in {"MONITOR_ESTABLISHED", "DEPENDENCIES_OBSERVED"}:
            return False
        if (self.inbox / "abort").exists() or (self.episode_dir / "containment-requested.json").exists():
            self.fail("EPISODE_ALREADY_INHIBITED")
            return False
        if healthy and self.emit("dependency_scope_observed", now):
            self.state = "DEPENDENCIES_OBSERVED"
            return True
        return False

    def observe_pre_start(self, now, live, *, operational_started):
        if self.state != "HELD" or not self.coverage(now):
            return False
        try:
            self.validate(live)
            if operational_started is not False:
                raise ValueError("MONITOR_START_ORDER_UNVERIFIED")
            if (self.inbox / "abort").exists() or (self.episode_dir / "containment-requested.json").exists():
                raise ValueError("EPISODE_ALREADY_INHIBITED")
        except (OSError, ValueError) as error:
            self.fail(str(error))
            return False
        if self.emit("monitor_established_before_graph", now, container=self.monitor.container):
            self.state = "MONITOR_ESTABLISHED"
            return True
        return False

    def validate(self, live):
        if live != self.context or not all((live.workflow, live.daemon, live.configuration)):
            raise ValueError("TARGET_BINDING_MISMATCH")
        if live.project != "rrm-r72":
            raise ValueError("WRONG_PROJECT")
        if not re.fullmatch("[0-9a-f]{64}", live.configuration):
            raise ValueError("UNBOUND_CONFIGURATION")
        roles = {g.role for g in live.generations}
        if roles not in ({"monitor", "simulator"}, {"monitor", "simulator", "robot"}):
            raise ValueError("UNEXPECTED_STOP_SCOPE")
        if len(live.generations) != len(roles):
            raise ValueError("DUPLICATE_ROLE")
        if len({g.container for g in live.generations}) != len(roles):
            raise ValueError("SHARED_CONTAINER")
        if len({g.cgroup for g in live.generations}) != len(roles):
            raise ValueError("SHARED_CGROUP")
        for g in live.generations:
            group = Path(g.cgroup)
            if (not re.fullmatch("[0-9a-f]{64}", g.container) or not g.start.isdecimal()
                    or g.image != IMAGES[g.role] or not group.is_absolute()
                    or group == Path("/") or ".." in group.parts):
                raise ValueError("UNBOUND_PROCESS_IDENTITY")
            if any(group in Path(other.cgroup).parents for other in live.generations if other != g):
                raise ValueError("OVERLAPPING_CGROUPS")

    def request(self, now, *, live, approved_bound_ns, bound_basis):
        """Return verified target IDs for an injected fixture, never send a signal."""
        if self.state in {"STOP_PENDING", "CONTAINED", "CRITICAL_HOLD"}:
            return ()
        if not self.check_time(now):
            return ()
        try:
            self.veto()
            durable_record(self.episode_dir / "containment-requested.json",
                           {"monotonic_ns": now, "configuration": self.context.configuration})
            self.validate(live)
        except (OSError, ValueError) as error:
            self.fail(f"REQUEST_REFUSED: {error}")
            return ()
        if not self.emit("stop_requested", now):
            return ()
        if type(approved_bound_ns) is not int or approved_bound_ns <= 0 or not bound_basis:
            self.fail("STOP_BOUND_UNVERIFIED")
            return ()
        if not self.coverage(now):
            self.fail("MONITOR_COVERAGE_UNVERIFIED")
            return ()
        self.targets = {g for g in live.generations if g.role != "monitor"}
        self.deadline, self.state = now + approved_bound_ns, "STOP_PENDING"
        if not self.emit("stop_plan_selected", now, bound_basis=bound_basis,
                         deadline_ns=self.deadline, targets=sorted(g.container for g in self.targets)):
            return ()
        return tuple(sorted(g.container for g in self.targets))

    def reported(self, now, *, exit_code):
        if self._pending(now):
            self.emit("command_reported", now, exit_code=exit_code)

    def _pending(self, now):
        if self.state != "STOP_PENDING" or not self.coverage(now):
            return False
        if now >= self.deadline:
            self.fail("STOP_ACCEPTANCE_DEADLINE")
            return False
        return True

    def acknowledgment(self, now, generation):
        if not self._pending(now):
            return
        if generation not in self.targets:
            self.fail("WRONG_ACK_GENERATION")
        elif self.emit("independent_acknowledgment", now, container=generation.container,
                       generation=generation.start):
            self.ack.add(generation)

    def absence(self, now, observations):
        if not self._pending(now):
            return
        if set(observations) != self.targets:
            self.fail("WRONG_ABSENCE_GENERATIONS")
            return
        if any(value is not True for value in observations.values()):
            if self.absence_at is not None:
                self.fail("DESCENDANT_REAPPEARED")
            return
        if self.ack != self.targets or self.absence_at is not None:
            return
        if self.emit("descendants_independently_absent", now, targets=sorted(g.container for g in observations)):
            self.absence_at = now
            self.complete(now)

    def complete(self, now):
        if now >= self.deadline:
            self.fail("STOP_ACCEPTANCE_DEADLINE")
        elif self.last_beat >= self.absence_at and self.emit("containment_observed", now, restoration=False):
            self.state, self.reason = "CONTAINED", "positive absence; restoration inhibited"

    def tick(self, now):
        if self.state == "STOP_PENDING":
            self._pending(now)
        elif self.state in {"MONITOR_ESTABLISHED", "DEPENDENCIES_OBSERVED"}:
            self.coverage(now)
