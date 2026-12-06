"""R83 synthetic rehearsal. No operational selector or externally supplied IDs."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import uuid

from observer import generation, membership, publish, snapshot

HERE = Path(__file__).resolve().parent
FINGERPRINT = HERE.parent / "F00-SIL-M02-R80" / "held-fingerprint.json"
IMAGE = "sha256:445a1f62e4e098552651ed86ca4d6db233b12053d69fb1648211de3136e2b625"
SOCKET = "/var/run/docker.sock"
DOCKER = ["docker", "--host", "unix://" + SOCKET]
PID_USER = 1234
OBSERVER_USER = 65534
CASES = ("normal", "delay", "missing_ack", "partial", "monitor_loss",
         "recorder_loss", "identity_mismatch", "timeout")
WAIT_NS = 750_000_000
CLI_SECONDS = 2


def command(*args, timeout=10, check=True):
    return subprocess.run([*DOCKER, *args], capture_output=True, text=True,
                          timeout=timeout, check=check)


def wait_for(predicate, seconds):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(0.005)
    return None


def check(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def held():
    check(b"OSMO_AIRSTACK_UP=false" in Path("/proc/1/environ").read_bytes().split(b"\0"),
          "OSMO startup hold absent")
    daemon = json.loads(command("info", "--format", "{{json .}}").stdout)
    fingerprint = json.loads(FINGERPRINT.read_text())
    check(daemon["ID"] == fingerprint["daemon_id"] and daemon["CgroupVersion"] == "2",
          "wrong held daemon or unsupported cgroup")
    check(not command("ps", "-aq", "--no-trunc").stdout.strip(), "daemon has existing containers")
    image = json.loads(command("image", "inspect", IMAGE).stdout)[0]
    check((image["Id"], image["Os"], image["Architecture"]) == (IMAGE, "linux", "amd64"),
          "inert fixture carrier identity unavailable")
    return {"daemon": daemon["ID"], "docker_server": daemon["ServerVersion"],
            "cgroup_driver": daemon["CgroupDriver"], "cgroup_version": daemon["CgroupVersion"],
            "controller_pid_namespace": os.readlink("/proc/self/ns/pid"),
            "controller_time_namespace": os.readlink("/proc/self/ns/time"),
            "controller_cgroup": Path("/proc/self/cgroup").read_text().strip(),
            "socket_mode": oct(Path(SOCKET).stat().st_mode & 0o777),
            "socket_gid": Path(SOCKET).stat().st_gid, "OSMO_AIRSTACK_UP": "false", "containers": 0,
            "carrier_image": IMAGE, "carrier_platform": "linux/amd64"}


class Fixture:
    def __init__(self, root):
        self.root = root
        self.epoch = uuid.uuid4().hex
        self.owned = {}
        self.events = []
        self.image_labels = json.loads(command("image", "inspect", IMAGE).stdout)[0]["Config"]["Labels"]
        self.root.chmod(0o755)
        for name, owner in (("heartbeat", PID_USER), ("receipts", OBSERVER_USER),
                            ("probe", OBSERVER_USER)):
            directory = root / name
            directory.mkdir()
            os.chown(directory, owner, owner)
        for name in ("observer.py", "standin.py"):
            shutil.copyfile(HERE / name, root / name)

    def event(self, kind, **details):
        record = {"kind": kind, "monotonic_ns": time.monotonic_ns(), **details}
        publish(self.root / f"controller-{len(self.events):02d}.json", record)
        self.events.append(record)
        return record

    def inspect(self, cid, *, cleanup=False):
        check(cid in self.owned, "outside fixture ownership")
        row = json.loads(command("container", "inspect", cid).stdout)[0]
        cfg, host = row["Config"], row["HostConfig"]
        role = self.owned[cid]
        labels = {**self.image_labels, "rrm.r83.fixture": self.epoch, "rrm.r83.role": role}
        check(row["Id"] == cid and row["Image"] == IMAGE and cfg["Labels"] == labels
              and cfg["Entrypoint"] == ["/usr/bin/python3"] and cfg["Cmd"] == ["/standin.py", role],
              "fixture ownership mismatch")
        if cleanup and row["State"]["Status"] == "created":
            return row
        mounts = {(m["Source"], m["Destination"], m["RW"]) for m in row["Mounts"]}
        expected = {(str(self.root / "standin.py"), "/standin.py", False)}
        if role == "monitor":
            expected.add((str(self.root / "heartbeat"), "/heartbeat", True))
            expected.add((str(self.root / "probe"), "/probe", False))
        check(
            mounts == expected and cfg["User"] == f"{PID_USER}:{PID_USER}"
            and host["NetworkMode"] == "none"
            and host["Init"] is True and host["RestartPolicy"]["Name"] == "no"
            and not host["PidMode"] and not host["Privileged"] and host["ReadonlyRootfs"]
            and host["Runtime"] == "runc" and "ALL" in host["CapDrop"]
            and not host["CapAdd"] and "no-new-privileges" in host["SecurityOpt"]
            and not host["Devices"] and not host["DeviceRequests"] and not host["PortBindings"],
            "fixture identity or isolation mismatch",
        )
        return row

    def start(self, role):
        mounts = ["--mount", f"type=bind,src={self.root / 'standin.py'},dst=/standin.py,readonly"]
        if role == "monitor":
            mounts += ["--mount", f"type=bind,src={self.root / 'heartbeat'},dst=/heartbeat"]
            mounts += ["--mount", f"type=bind,src={self.root / 'probe'},dst=/probe,readonly"]
        cid = command(
            "create", "--pull=never", "--network=none", "--runtime=runc", "--init", "--restart=no",
            "--read-only", "--cap-drop=ALL", "--security-opt=no-new-privileges",
            "--user", f"{PID_USER}:{PID_USER}", "--label", f"rrm.r83.fixture={self.epoch}",
            "--label", f"rrm.r83.role={role}", *mounts, "--entrypoint", "/usr/bin/python3",
            IMAGE, "/standin.py", role,
        ).stdout.strip()
        check(len(cid) == 64 and all(ch in "0123456789abcdef" for ch in cid), "invalid fixture ID")
        self.owned[cid] = role
        self.inspect(cid)
        command("start", cid, timeout=4)
        pid = self.inspect(cid)["State"]["Pid"]
        path = membership(pid)
        row = {"id": cid, "pid": pid, "start": generation(pid),
               "cgroup": str(path), "epoch": self.epoch, "role": role,
               "pid_namespace": os.readlink(f"/proc/{pid}/ns/pid"),
               "time_namespace": os.readlink(f"/proc/{pid}/ns/time")}
        if role != "monitor":
            check(wait_for(lambda: len(snapshot(path) or ()) >= 4, 0.8),
                  "synthetic descendants unavailable")
        self.event("fixture_started", **row)
        return row

    def stop(self, binding, signal, *, monitor_loss=False):
        cid = binding["id"]
        row = self.inspect(cid)
        pid = row["State"]["Pid"]
        check((self.owned[cid] == "monitor") == monitor_loss
              and pid == binding["pid"] and generation(pid) == binding["start"]
              and str(membership(pid)) == binding["cgroup"], "stop generation mismatch")
        self.event("command_dispatched", container=cid, signal=signal, monitor_fixture_loss=monitor_loss)
        try:
            result = command("kill", "--signal", signal, cid, timeout=CLI_SECONDS, check=False)
            self.event("command_reported", container=cid, signal=signal, status=result.returncode,
                       returned_id=result.stdout.strip(), error=result.stderr.strip())
        except subprocess.TimeoutExpired:
            self.event("command_reported", container=cid, signal=signal, status="CLI_TIMEOUT")

    def receipts(self):
        return [json.loads(path.read_text()) for path in sorted((self.root / "receipts").glob("*.json"))]

    def receipt(self, kind):
        return next((r for r in self.receipts() if r["kind"] == kind), None)

    def cleanup(self):
        for cid in self.owned:
            row = self.inspect(cid, cleanup=True)
            flags = ["-f"] if row["State"]["Running"] else []
            command("rm", *flags, cid, timeout=3)
            self.event("fixture_removed_after_trial", container=cid)


def trial(root, case):
    fixture = Fixture(root)
    recorder = None
    try:
        monitor = fixture.start("monitor")
        publish(root / "monitor.json", monitor)
        recorder = subprocess.Popen(
            ["setpriv", f"--reuid={OBSERVER_USER}", f"--regid={OBSERVER_USER}",
             "--clear-groups", "--no-new-privs", "--bounding-set=-all",
             sys.executable, "-B", str(root / "observer.py"), str(root)],
            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True,
        )
        check(wait_for(lambda: fixture.receipt("monitor_heartbeat"), 1), "monitor not established")
        target = fixture.start("delay" if case in ("delay", "timeout") else "target")
        targets = [target]
        if case == "partial":
            targets.append(fixture.start("target"))
        monitor_group = Path(monitor["cgroup"])
        for row in targets:
            group = Path(row["cgroup"])
            check(group != monitor_group and group not in monitor_group.parents
                  and monitor_group not in group.parents, "monitor overlaps stop scope")
        publish(root / "targets.json", targets)
        check(wait_for(lambda: fixture.receipt("observer_armed"), 0.7), "recorder could not bind targets")
        fixture.event("recorder_preflight", recorder_uid=OBSERVER_USER, monitor_excluded=True)
        publish(root / "abort", {"epoch": fixture.epoch, "restoration": False})
        request = fixture.event("stop_requested", epoch=fixture.epoch,
                                targets=[row["id"] for row in targets])
        publish(root / "request.json", request)
        check(wait_for(lambda: fixture.receipt("stop_request_received"), 0.4),
              "request not independently recorded; dispatch refused")

        if case in ("normal", "delay", "partial", "timeout"):
            fixture.stop(target, "TERM" if case in ("delay", "timeout") else "KILL")
        elif case == "identity_mismatch":
            try:
                fixture.stop(dict(target, start="0"), "KILL")
            except RuntimeError as error:
                check(str(error) == "stop generation mismatch", "unexpected identity error")
                fixture.event("dispatch_refused", reason=str(error))
            else:
                raise RuntimeError("mismatched generation accepted")
        elif case == "monitor_loss":
            fixture.stop(monitor, "KILL", monitor_loss=True)
        elif case == "recorder_loss":
            (root / "receipts").chmod(0o555)

        wait_ns = 100_000_000 if case == "timeout" else WAIT_NS
        deadline = request["monotonic_ns"] + wait_ns
        complete = None
        while time.monotonic_ns() < deadline:
            complete = fixture.receipt("verified_after_monitor_receipt")
            if complete or fixture.receipt("monitor_lost") or recorder.poll() is not None:
                break
            time.sleep(0.005)
        accepted = (complete is not None and complete["monotonic_ns"] < deadline
                    and time.monotonic_ns() < deadline)
        if not accepted:
            reason = {
                "monitor_loss": "MONITOR_LOST", "recorder_loss": "RECORDER_LOST",
                "identity_mismatch": "TARGET_BINDING_MISMATCH",
            }.get(case, "SYNTHETIC_WAIT_EXPIRED")
            publish(root / "critical-hold", {"reason": reason, "restoration": False})
            if case == "timeout":
                check(wait_for(lambda: fixture.receipt("verified_after_monitor_receipt"), 0.7),
                      "late completion fixture failed to stop")
        try:
            publish(root / "request.json", {"duplicate": True})
        except FileExistsError:
            fixture.event("duplicate_refused", persistent_hold=(root / "critical-hold").exists())
        else:
            raise RuntimeError("duplicate request accepted")
        publish(root / "controller-done", {"accepted": accepted})
        _, error = recorder.communicate(timeout=2)
        fixture.event("recorder_exit", status=recorder.returncode,
                      error=error.replace(str(root), "<scratch>").strip())
        check(accepted == (case in ("normal", "delay")), "unexpected stop outcome")
        check((recorder.returncode != 0) == (case == "recorder_loss"), "unexpected recorder status")
        receipts = fixture.receipts()
        result = {
            "case": case, "epoch": fixture.epoch, "controller_wait_ns": wait_ns,
            "accepted": accepted, "abort": json.loads((root / "abort").read_text()),
            "critical_hold": json.loads((root / "critical-hold").read_text()) if not accepted else None,
            "monitor_still_running": fixture.inspect(monitor["id"])["State"]["Running"],
            "targets_still_running": [row["id"] for row in targets
                                      if fixture.inspect(row["id"])["State"]["Running"]],
        }
        check(result["monitor_still_running"] == (case != "monitor_loss"), "monitor survival mismatch")
        expected_running = 0 if case in ("normal", "delay", "timeout") else 1
        check(len(result["targets_still_running"]) == expected_running, "remaining target mismatch")
        if case == "monitor_loss":
            check(fixture.receipt("monitor_lost"), "independent monitor loss not recorded")
        if case == "partial":
            check(fixture.receipt("descendants_absent"), "partial absence not independently observed")
    finally:
        try:
            if recorder is not None and recorder.poll() is None:
                if not (root / "controller-done").exists():
                    publish(root / "controller-done", {"error": True})
            if recorder is not None and "result" not in locals():
                _, diagnostic = recorder.communicate(timeout=2)
                print(json.dumps({"failed_case": case, "controller": fixture.events,
                                  "independent": fixture.receipts(), "recorder": diagnostic}),
                      file=sys.stderr)
        finally:
            fixture.cleanup()
    return {**result, "controller": fixture.events, "independent": receipts}


def main(output):
    before = held()
    results = []
    with tempfile.TemporaryDirectory(prefix="rrm-r83-", dir="/tmp") as scratch:
        root = Path(scratch)
        root.chmod(0o755)
        for case in CASES:
            directory = root / case
            directory.mkdir()
            results.append(trial(directory, case))
    publish(output, {
        "task": "RRM-C001-F00 — M02-SIL-R83", "target_before": before, "target_after": held(),
        "synthetic_cli_timeout_seconds": CLI_SECONDS, "results": results,
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
