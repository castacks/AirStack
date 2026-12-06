"""Read-only kernel/heartbeat observation for the R83 disposable rehearsal."""
import json
import os
from pathlib import Path
import secrets
import select
import sys
import tempfile
import time

CGROUP = Path("/sys/fs/cgroup")


def publish(path, value):
    """Publish a complete receipt exactly once, even if a writer is interrupted."""
    with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".pending-") as record:
        os.fchmod(record.fileno(), 0o644)
        record.write(json.dumps(value, sort_keys=True, indent=2).encode() + b"\n")
        record.flush()
        os.fsync(record.fileno())
        os.link(record.name, path)
        directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)


def generation(pid):
    rest = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return rest[19]


def membership(pid):
    raw = Path(f"/proc/{pid}/cgroup").read_text().strip()
    if not raw.startswith("0::/") or "\n" in raw:
        raise ValueError("not one unified cgroup")
    path = CGROUP / raw[4:]
    if not path.is_dir() or CGROUP not in path.resolve().parents:
        raise ValueError("non-target cgroup")
    return path


def snapshot(path):
    """Require all child groups to be readable. Missing evidence is not emptiness."""
    try:
        path.stat()
    except FileNotFoundError:
        return None
    pids = set()
    groups = [path]
    for index, group in enumerate(groups):
        if index >= 128:
            raise ValueError("synthetic group bound exceeded")
        for entry in group.iterdir():
            if entry.is_dir():
                groups.append(entry)
        pids.update(int(p) for p in (group / "cgroup.procs").read_text().split())
    return pids


def same_process(pid, start):
    try:
        return generation(pid) == start
    except FileNotFoundError:
        return False


def run(root):
    if os.getuid() != 65534 or os.access("/var/run/docker.sock", os.W_OK):
        raise RuntimeError("observer must have no Docker write authority")
    monitor = json.loads((root / "monitor.json").read_text())
    monitor_fd = os.pidfd_open(monitor["pid"])
    monitor_poll = select.poll()
    monitor_poll.register(monitor_fd, select.POLLIN)
    monitor_group = membership(monitor["pid"])
    observer_group = membership(os.getpid())
    if generation(monitor["pid"]) != monitor["start"] or str(monitor_group) != monitor["cgroup"]:
        raise ValueError("wrong monitor generation")
    seq = 0

    def emit(kind, **data):
        nonlocal seq
        seq += 1
        publish(root / "receipts" / f"{seq:04d}.json",
                {"kind": kind, "monotonic_ns": time.monotonic_ns(),
                 "epoch": monitor["epoch"], **data})

    emit("observer_started", uid=os.getuid(), groups=os.getgroups(), docker_socket_write=False,
         cgroup=str(observer_group), pid_namespace=os.readlink("/proc/self/ns/pid"),
         time_namespace=os.readlink("/proc/self/ns/time"))
    deadline = time.monotonic_ns() + 8_000_000_000  # Fixture lifetime only.
    targets = {}
    last_sample = time.monotonic_ns()
    gap_max = 0
    last_beat = 0
    last_receipt = time.monotonic_ns()
    last_complete = None
    proof = None
    request_seen = False
    while time.monotonic_ns() < deadline:
        now = time.monotonic_ns()
        gap_max = max(gap_max, now - last_sample)
        last_sample = now
        if monitor_poll.poll(0):
            emit("monitor_lost", monitor=monitor["id"], reason="pidfd ready")
            return
        try:
            sequence, reply = (root / "heartbeat" / "latest").read_text().split()
        except FileNotFoundError:
            sequence, reply = "0", "-"
        if now - last_receipt >= 500_000_000:
            emit("monitor_lost", monitor=monitor["id"], reason="stale heartbeat")
            return
        if int(sequence) > last_beat:
            last_beat = int(sequence)
            last_receipt = now
            emit("monitor_heartbeat", monitor=monitor["id"], sequence=last_beat, reply=reply)
            if proof is not None and reply == proof:
                emit("verified_after_monitor_receipt", observed_sample_gap_ns=gap_max,
                     all_targets_absent_ns=last_complete)
                return
        if not targets and (root / "targets.json").is_file():
            for row in json.loads((root / "targets.json").read_text()):
                path = membership(row["pid"])
                if generation(row["pid"]) != row["start"] or str(path) != row["cgroup"]:
                    raise ValueError("target generation/cgroup mismatch")
                outside = [monitor_group, observer_group, *(t["path"] for t in targets.values())]
                if any(path == group or path in group.parents or group in path.parents for group in outside):
                    raise ValueError("overlapping fixture cgroups")
                pids = snapshot(path)
                if pids is None or row["pid"] not in pids:
                    raise ValueError("target init absent from bound cgroup")
                if os.access(path / "cgroup.procs", os.W_OK):
                    raise ValueError("observer can move cgroup processes")
                members = {pid: generation(pid) for pid in pids}
                watcher = select.poll()
                fd = os.pidfd_open(row["pid"])
                watcher.register(fd, select.POLLIN)
                targets[row["id"]] = {
                    "path": path, "members": members, "poll": watcher, "fd": fd,
                    "last_nonempty_ns": now, "exit": False, "absent": False,
                }
                emit("target_bound", container=row["id"], start=row["start"],
                     members=members, cgroup=str(path))
            emit("observer_armed", target_count=len(targets))
        if targets and not request_seen and (root / "request.json").is_file():
            request = json.loads((root / "request.json").read_text())
            if request["monotonic_ns"] > now:
                continue  # Publication raced this sample's timestamp.
            if (set(request["targets"]) != set(targets) or request["epoch"] != monitor["epoch"]
                    or not (root / "abort").is_file()):
                raise ValueError("invalid fixture stop request")
            emit("stop_request_received", targets=sorted(targets), request_ns=request["monotonic_ns"])
            request_seen = True
        for cid, target in targets.items():
            if not target["exit"] and target["poll"].poll(0):
                target["exit"] = True
                emit("init_exit_observed", container=cid)
            # Compare the cgroup and pinned process generations independently.
            try:
                pids = snapshot(target["path"])
            except FileNotFoundError:
                continue  # Removal race; require a subsequent complete sample.
            existing = [p for p, start in target["members"].items() if same_process(p, start)]
            if pids or existing:
                target["last_nonempty_ns"] = now
            elif target["exit"] and not target["absent"]:
                target["absent"] = True
                emit("descendants_absent", container=cid,
                     cgroup="removed" if pids is None else "empty",
                     last_nonempty_ns=target["last_nonempty_ns"], observed_ns=time.monotonic_ns())
        if request_seen and last_complete is None and targets and all(t["absent"] for t in targets.values()):
            last_complete = time.monotonic_ns()
            proof = secrets.token_hex(16)
            stage = root / "probe" / ".next"
            stage.write_text(proof + "\n")
            stage.replace(root / "probe" / "after-absence")
            emit("post_absence_challenge", challenge=proof)
        if (root / "controller-done").exists():
            emit("observation_ended", observed_sample_gap_ns=gap_max,
                 pending=[cid for cid, target in targets.items() if not target["absent"]])
            return
        time.sleep(0.01)
    emit("observation_timeout", observed_sample_gap_ns=gap_max)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
