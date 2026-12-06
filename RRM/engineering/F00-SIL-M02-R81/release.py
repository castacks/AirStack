"""One-shot PD authorization reader. This module cannot issue an authorization."""
import base64
import hashlib
import json
import os
from pathlib import Path
import stat
import subprocess
import tempfile
import threading
import time
from enum import Enum


LAUNCH = Path("/root/AirStack/stacks/full_default/launch")
REVIEW = Path("/rrm/r81-review")
KEY = REVIEW / "pd-public.pem"
FINGERPRINT = REVIEW / "fingerprint.json"
TARGET = REVIEW / "target-record.json"
ENVIRONMENT = {
    "ROBOT_NAME", "ROS_DOMAIN_ID", "FCU_URL", "TGT_SYSTEM", "AIRSTACK_STACK_DIR",
    "AIRSTACK_STACK_ENTRY", "AUTOLAUNCH", "RECORD_BAGS", "DEBUG_RVIZ", "URDF_FILE",
    "RRM_R74_MONITOR_GIDS", "RRM_R74_STARTUP_S", "RRM_R74_FRESHNESS_S", "RRM_R74_DURATION_S",
}
FILES = {
    LAUNCH / name for name in (
        "f00_m04b.launch.xml", "stack.launch.xml", "m04a_release.launch.xml",
        "interface_r81.launch.py", "gate_ticket.launch.py", "candidate_r81.sh",
    )
} | {
    KEY, TARGET, Path("/rrm/r81/release.py"),
    Path("/rrm/r81/stage_interlock.py"), Path("/rrm/r74/interlock.py"),
    Path("/rrm/r73/startup_watch.py"),
    Path("/rrm-m04a/install/interface_bringup/share/interface_bringup/launch/interface.launch.py"),
    Path("/rrm-m04a/install/interface_bringup/lib/interface_bringup/wait_for_mavros.py"),
    Path("/rrm-m04a/install/interface_bringup/share/interface_bringup/launch/mavros_px4.launch.xml"),
    Path("/rrm-m04a/install/interface_bringup/share/interface_bringup/config/px4_config.yaml"),
    Path("/root/AirStack/robot/ros_ws/install/robot_interface/lib/robot_interface/robot_interface_node"),
    Path("/root/AirStack/robot/ros_ws/install/robot_interface/lib/robot_interface/odometry_conversion"),
    Path("/root/AirStack/robot/ros_ws/install/mavros_interface/lib/libmavros_interface.so"),
    Path("/root/AirStack/robot/ros_ws/install/trajectory_controller/lib/trajectory_controller/trajectory_controller"),
}


class State(Enum):
    HELD = "HELD"
    STAGE_C_READY = "STAGE_C_READY"
    STAGE_D_RELEASED = "STAGE_D_RELEASED"
    CONSUMED = "CONSUMED"
    DENIED = "DENIED"
    EXPIRED = "EXPIRED"
    ABORTED = "ABORTED"


TERMINAL = {State.DENIED, State.EXPIRED, State.ABORTED}


def digest(data):
    return hashlib.sha256(data).hexdigest()


def file_digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def no_duplicate_keys(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("duplicate JSON field")
        result[key] = value
    return result


def decode(data):
    return json.loads(data, object_pairs_hook=no_duplicate_keys)


def encoded(payload):
    return json.dumps(payload, sort_keys=True, separators=(",", ":"), ensure_ascii=True).encode("ascii")


def read_bounded(path, limit=16384):
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, "rb") as stream:
        if not stat.S_ISREG(os.fstat(stream.fileno()).st_mode):
            raise ValueError("expected a regular file")
        data = stream.read(limit + 1)
        if len(data) > limit:
            raise ValueError("file exceeds envelope bound")
        return data


def durable_record(path, value):
    with path.open("xb") as record:
        record.write(encoded(value) + b"\n")
        record.flush()
        os.fsync(record.fileno())
    fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def verify_signature(key, payload, signature):
    public_key = read_bounded(key)
    with tempfile.TemporaryDirectory(prefix="rrm-r81-verify-") as name:
        directory = Path(name)
        for filename, data in (
            ("payload", encoded(payload)), ("signature", signature), ("public", public_key)
        ):
            (directory / filename).write_bytes(data)
        result = subprocess.run(
            ["openssl", "pkeyutl", "-verify", "-pubin", "-rawin",
             "-inkey", str(directory / "public"), "-in", str(directory / "payload"),
             "-sigfile", str(directory / "signature")],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2,
        )
    return result.returncode == 0


class Fingerprint:
    def __init__(self, expected, manifest=FINGERPRINT, files=FILES):
        self.expected, self.manifest, self.files = expected, manifest, files

    def verify(self):
        raw = read_bounded(self.manifest)
        if digest(raw) != self.expected:
            raise ValueError("reviewed fingerprint drift")
        entries = decode(raw)
        if not isinstance(entries, dict) or set(entries) != {str(path) for path in self.files}:
            raise ValueError("incomplete or unexpected fingerprint coverage")
        for path in self.files:
            if file_digest(path) != entries[str(path)]:
                raise ValueError(f"fingerprinted file changed: {path}")
        if TARGET in self.files:
            target = decode(read_bounded(TARGET))
            environment = target.get("robot_environment") if isinstance(target, dict) else None
            if environment != {name: os.environ.get(name) for name in ENVIRONMENT} or None in (
                os.environ.get(name) for name in ENVIRONMENT
            ):
                raise ValueError("reviewed robot environment differs")


class Release:
    def __init__(self, directory, inbox, episode, fingerprint, *, key=KEY,
                 wall=time.time_ns, mono=time.monotonic_ns, record=durable_record):
        self.directory, self.inbox, self.episode = directory, inbox, episode
        self.fingerprint, self.key = fingerprint, key
        self.wall, self.mono, self.record = wall, mono, record
        self.opened = self.last_wall = wall()
        self.state = State.HELD
        self.reason = "default inhibit"
        self.ready_wall = None
        self.approval = self.expiry_wall = self.expiry_mono = None
        self.lock = threading.Lock()
        self.fingerprint.verify()
        self.record(directory / "stage-c-episode.json",
                    {"episode": episode, "configuration": fingerprint.expected,
                     "created_unix_ns": self.opened})

    def _latch(self, state, reason):
        if self.state not in TERMINAL:
            self.state, self.reason = state, reason

    def abort(self, reason):
        with self.lock:
            self._latch(State.ABORTED, reason)

    def _inhibited(self):
        if self.state in TERMINAL:
            return True
        try:
            (self.inbox.parent / "abort").lstat()
        except FileNotFoundError:
            return False
        except OSError as error:
            self._latch(State.DENIED, f"cannot inspect abort marker: {error}")
        else:
            self._latch(State.ABORTED, "operator abort marker present")
        return True

    def _current_wall(self):
        now = self.wall()
        if now < self.last_wall:
            raise ValueError("wall clock moved backwards")
        self.last_wall = now
        return now

    def _check_expiry(self):
        if self._current_wall() >= self.expiry_wall or self.mono() >= self.expiry_mono:
            self._latch(State.EXPIRED, "Stage D authorization expired")
            return False
        return True

    def observe(self, healthy):
        with self.lock:
            if self._inhibited():
                return
            if not healthy:
                if self.state is not State.HELD:
                    self._latch(State.ABORTED, "fresh Stage C evidence lost")
                return
            if self.state is not State.HELD:
                return
            try:
                self.ready_wall = self._current_wall()
                self.record(self.directory / "stage-c-ready.json", {
                    "episode": self.episode, "configuration": self.fingerprint.expected,
                    "ready_unix_ns": self.ready_wall,
                })
                self.state, self.reason = State.STAGE_C_READY, "fresh dependency evidence; awaiting PD"
            except (OSError, ValueError) as error:
                self._latch(State.DENIED, str(error))

    def offer(self):
        with self.lock:
            if self._inhibited() or self.state is not State.STAGE_C_READY:
                return False
            try:
                raw = read_bounded(self.inbox)
            except FileNotFoundError:
                return False
            except (OSError, ValueError) as error:
                self._latch(State.DENIED, str(error))
                return False
            try:
                envelope = decode(raw)
                if set(envelope) != {"payload", "signature"}:
                    raise ValueError("invalid envelope fields")
                payload = envelope["payload"]
                if set(payload) != {"decision", "episode", "configuration", "issued_unix_ns", "expires_unix_ns"}:
                    raise ValueError("invalid authorization fields")
                if (payload["decision"] != "RRM-C001-F00/M02-SIL-R81/STAGE-D" or
                        payload["episode"] != self.episode or
                        payload["configuration"] != self.fingerprint.expected):
                    raise ValueError("wrong authorization scope, episode or fingerprint")
                signature = base64.b64decode(envelope["signature"], validate=True)
                if len(signature) != 64 or not verify_signature(self.key, payload, signature):
                    raise ValueError("unverified PD signature")
                mono = self.mono()
                now = self._current_wall()
                issued, expires = payload["issued_unix_ns"], payload["expires_unix_ns"]
                if type(issued) is not int or type(expires) is not int or not self.ready_wall <= issued <= now or expires <= issued:
                    raise ValueError("invalid authorization validity interval")
                if now >= expires:
                    self._latch(State.EXPIRED, "Stage D authorization expired")
                    return False
                self.fingerprint.verify()
                # The expiry is checked by wall and elapsed time after acceptance.
                self.expiry_wall, self.expiry_mono = expires, mono + expires - now
                self.approval = digest(raw)
                self.record(self.directory / "stage-d-released.json", {
                    "authorization_sha256": self.approval, "payload": payload,
                })
                self.state, self.reason = State.STAGE_D_RELEASED, "PD authorization recorded"
                return True
            except (ValueError, OSError, TypeError, KeyError, subprocess.SubprocessError) as error:
                self._latch(State.DENIED, str(error))
                return False

    def consume(self, healthy):
        with self.lock:
            if self._inhibited() or self.state is not State.STAGE_D_RELEASED:
                return False
            if not healthy:
                self._latch(State.ABORTED, "dependency loss before consumption")
                return False
            try:
                if self._inhibited() or not self._check_expiry():
                    return False
                self.fingerprint.verify()
                self.record(self.directory / "stage-d-consumed.json", {
                    "authorization_sha256": self.approval, "episode": self.episode,
                    "configuration": self.fingerprint.expected,
                })
                if self._inhibited() or not self._check_expiry():
                    return False
                self.state, self.reason = State.CONSUMED, "one Stage D admission spent"
                return True
            except (OSError, ValueError) as error:
                self._latch(State.DENIED, str(error))
                return False

    def current(self, *, verify_files=False):
        with self.lock:
            if self._inhibited() or self.state is not State.CONSUMED:
                return False
            try:
                if not self._check_expiry():
                    return False
                if verify_files:
                    self.fingerprint.verify()
                return not self._inhibited() and self._check_expiry()
            except (OSError, ValueError) as error:
                self._latch(State.DENIED, str(error))
                return False
