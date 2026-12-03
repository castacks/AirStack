"""Finalize Kit worker evidence before close and verify it after process exit."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import sys
from tempfile import NamedTemporaryFile


T17 = Path(__file__).resolve().parent.parent / "kit-bootstrap"
STAGE = "physics-sil/fresh-geometry/stage.usda"
MARKER = "T19_BOOTSTRAP_COMMITTED "
READY = re.compile(r"^\[\d+\.\d+s\] app ready$", re.MULTILINE)
STARTED = "Simulation App Startup Complete"
SHUTDOWN = "Simulation App Shutting Down"


def write_report(output, report):
    payload = (json.dumps(report, sort_keys=True) + "\n").encode()
    with NamedTemporaryFile(dir=output, prefix=".bootstrap-", delete=False) as pending:
        temporary = Path(pending.name)
        try:
            pending.write(payload)
            pending.flush()
            os.fsync(pending.fileno())
            pending.close()
            temporary.replace(output / "bootstrap.json")
            directory = os.open(output, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            temporary.unlink(missing_ok=True)
    print(MARKER + sha256(payload).hexdigest(), flush=True)


def worker(args):
    sys.path.insert(0, str(T17))
    from bootstrap import FRESH, KIT_CONFIG, check_runtime, check_worker

    report = {"schema": "M11-SIL-T19/bootstrap-v1", "mode": args.mode, "run_id": args.run_id,
              "approval": args.approval, "uid": os.getuid(), "gid": os.getgid(),
              "filesystem": "FAIL", "python_kit": "NOT_RUN", "usd_imports": "NOT_VERIFIED",
              "authored_stage": "NOT_VERIFIED", "usd_version": None, "stage_sha256": None,
              "native_acquisition": "NOT_RUN", "error": None}
    app = None
    try:
        check_worker(args.output)
        report["filesystem"] = "PASS"
        if args.mode == "--smoke":
            report["python_kit"] = "FAIL"
            sys.argv[:] = sys.argv[:1]
            from isaacsim import SimulationApp

            app = SimulationApp(KIT_CONFIG)
            report["python_kit"] = "PASS"
            report["usd_version"] = check_runtime(app)
            report["stage_sha256"] = sha256((FRESH / "stage.usda").read_bytes()).hexdigest()
            report["usd_imports"] = report["authored_stage"] = "PASS"
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        raise
    finally:
        try:
            if report["filesystem"] == "PASS":
                write_report(args.output, report)
        finally:
            if app is not None:
                app.close()


def report_status(output, mode, run_id, approval, stage_sha256):
    payload = (output / "bootstrap.json").read_bytes()
    report = json.loads(payload)
    if not isinstance(report, dict) or payload != (json.dumps(report, sort_keys=True) + "\n").encode():
        raise ValueError("incomplete or noncanonical worker report")
    smoke = mode == "--smoke"
    version = report.get("usd_version")
    if smoke and (not isinstance(version, list) or len(version) != 3
                  or any(type(part) is not int or part < 0 for part in version)):
        raise ValueError("invalid USD version")
    expected = {"schema": "M11-SIL-T19/bootstrap-v1", "mode": mode, "run_id": run_id,
                "approval": approval, "uid": 1234, "gid": 1234, "filesystem": "PASS",
                "python_kit": "PASS" if smoke else "NOT_RUN",
                "usd_imports": "PASS" if smoke else "NOT_VERIFIED",
                "authored_stage": "PASS" if smoke else "NOT_VERIFIED",
                "usd_version": version if smoke else None,
                "stage_sha256": stage_sha256 if smoke else None,
                "native_acquisition": "NOT_RUN", "error": None}
    if report != expected or (output / "capture").exists():
        raise ValueError("worker report contradicts the expected gates")

    log = (output / "worker.log").read_text(errors="replace")
    marker = MARKER + sha256(payload).hexdigest()
    if log.count(MARKER) != 1 or marker not in log.splitlines():
        raise ValueError("missing or inconsistent report hash in worker log")
    if "Traceback (most recent call last):" in log:
        raise ValueError("worker traceback contradicts reported success")
    ready = list(READY.finditer(log))
    if smoke:
        # Kit can flush its startup-complete banner after the Python hash marker.
        # The worker only emits a passing report after SimulationApp returns.
        if len(ready) != 1 or log.count(STARTED) != 1 or log.count(SHUTDOWN) != 1 or not (
            ready[0].start() < log.index(marker) < log.index(SHUTDOWN)
            and ready[0].start() < log.index(STARTED) < log.index(SHUTDOWN)
        ):
            raise ValueError("report was not committed between Kit startup and shutdown")
    elif ready or STARTED in log or SHUTDOWN in log:
        raise ValueError("Kit started during filesystem preflight")


def host_result(output, attached_exit, mode, run_id, approval, stage_sha256):
    state = json.loads((output / "container-state.json").read_bytes())
    restored = (output / "operational-before.txt").read_bytes() == (output / "operational-after.txt").read_bytes()
    result = {"exit_code": state["ExitCode"], "attached_exit_code": attached_exit,
              "oom_killed": state["OOMKilled"], "exited": state["Status"] == "exited", "restored": restored,
              "clean_exit": (state["Status"] == "exited" and state["Pid"] == 0 and not state["Running"]
                             and not state["Dead"] and not state["OOMKilled"] and not state["Error"]
                             and state["ExitCode"] == attached_exit == 0), "worker_gates_match": False}
    try:
        report_status(output, mode, run_id, approval, stage_sha256)
    except (OSError, ValueError) as error:
        result["report_error"] = str(error)
    else:
        result["worker_gates_match"] = True
    result["accepted"] = result["clean_exit"] and restored and result["worker_gates_match"]
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("preflight", "smoke"))
    parser.add_argument("--approval", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--attached-exit", type=int, help="verify from the host after the worker exits")
    args = parser.parse_args()
    args.mode = "--" + args.mode
    if not args.approval.strip() or not args.run_id.strip():
        parser.error("approval and run identifier are required")
    if args.attached_exit is None:
        worker(args)
    else:
        stage_hash = sha256((args.output / "input" / STAGE).read_bytes()).hexdigest()
        result = host_result(args.output, args.attached_exit, args.mode, args.run_id, args.approval, stage_hash)
        (args.output / "host-result.json").write_text(json.dumps(result, sort_keys=True) + "\n")
        raise SystemExit(0 if result["accepted"] else 2)


if __name__ == "__main__":
    main()
