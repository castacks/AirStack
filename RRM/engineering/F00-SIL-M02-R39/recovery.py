"""Offline-qualified RRM rollback coordinator. No OS/ROS/control APIs.

Adapters supply verified process views and the existing original-only launcher.
The immutable R37 stop helper still owns its unchanged three-second deadline.
A critical/failed stop permanently forbids diagnostic capture for this session.
"""
from dataclasses import dataclass,field

@dataclass(frozen=True)
class View:
    pid: int
    start_ticks: str
    alive: bool
    identity_verified: bool
    original_verified: bool
    state: str = 'S'

@dataclass(frozen=True)
class Result:
    state: str
    role: str = ''
    complete: bool = False

@dataclass
class Recovery:
    stop_requested: set = field(default_factory=set)
    starts: dict = field(default_factory=lambda: {'server':0,'native':0})
    started_identity: dict = field(default_factory=dict)
    capture_failed: bool = False
    halted: Result | None = None
    complete: bool = False

    def requested_stop(self,role):
        if role not in self.starts:
            raise ValueError('UNKNOWN_ROLE')
        self.stop_requested.add(role)

    def fail_capture(self):
        self.capture_failed=True

    def capture_allowed(self,normal_stops_complete):
        return normal_stops_complete and not self.capture_failed and self.halted is None

    def halt(self,state,role=''):
        self.capture_failed=True
        self.halted=Result(state,role)
        return self.halted

    def step(self,observe,start_original,server_safe):
        """One bounded step: verify server first, then native, launch at most once.

        observe(role) must fail rather than call unknown/reused PIDs 'absent'.
        server_safe(view) is a passive, fresh, provenance-checked observation.
        start_original(role) returns the original PID/start ticks after mapping,
        with exact original env/argv/config; it cannot select diagnostics.
        No implicit wait, retry, signal, threshold, or fallback is hidden here.
        """
        if self.halted:
            return self.halted
        for role in ('server','native'):
            try:
                view=observe(role)
            except Exception:
                return self.halt('PROCESS_OBSERVATION_FAILED',role)
            if not view.identity_verified:
                return self.halt('PROCESS_IDENTITY_UNVERIFIED',role)
            # A dead child still present as zombie counts as exited, as in R37.
            alive=view.alive and view.state!='Z'
            started=self.started_identity.get(role)
            if started and (view.pid,view.start_ticks)!=started:
                return self.halt('RESTORED_IDENTITY_CHANGED',role)
            if alive:
                if role in self.stop_requested and not self.starts[role]:
                    return self.halt('SHUTDOWN_PENDING_NOT_RESTORED',role)
                if not view.original_verified:
                    return self.halt('ORIGINAL_COMPONENT_UNVERIFIED',role)
            else:
                if self.starts[role]:
                    return self.halt('ORIGINAL_RESTORE_EXITED_NO_RETRY',role)
                # Reserve the one attempt BEFORE a launcher can raise.
                self.starts[role]=1
                try:
                    launched=start_original(role)
                except Exception:
                    return self.halt('ORIGINAL_RESTORE_LAUNCH_FAILED_NO_RETRY',role)
                if (not launched.identity_verified or not launched.original_verified
                        or not launched.alive or launched.state=='Z'):
                    return self.halt('ORIGINAL_RESTORE_MAPPING_UNVERIFIED',role)
                self.started_identity[role]=(launched.pid,launched.start_ticks)
                self.complete=False
                return Result('ORIGINAL_STARTED_VERIFY_OBSERVATION',role)
            if role=='server':
                try:
                    safe=server_safe(view)
                except Exception:
                    return self.halt('SERVER_SAFETY_OBSERVATION_FAILED',role)
                if safe is not True:
                    self.complete=False
                    return Result('AWAIT_FRESH_SAFE_ORIGINAL_SERVER',role)
        self.complete=True
        return Result('ORIGINAL_COMPONENTS_VERIFIED',complete=True)
