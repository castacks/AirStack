"""Connect the qualified Kit bootstrap to the frozen T13 acquisition once."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import shutil
import sys
import traceback


PHYSICS_SIL = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PHYSICS_SIL / "kit-evidence"))
from finalize import MARKER, READY, SHUTDOWN, STARTED, STAGE, write_report


def acquire(args):
    sys.path.insert(0, str(PHYSICS_SIL / "kit-bootstrap"))
    from bootstrap import FRESH, KIT_CONFIG, check_runtime, check_worker

    report = {"schema": "M11-SIL-T20/acquisition-v1", "mode": "--acquire",
              "approval": args.approval, "run_id": args.run_id, "uid": os.getuid(), "gid": os.getgid(),
              "filesystem": "FAIL", "python_kit": "NOT_RUN", "usd_imports": "NOT_VERIFIED",
              "authored_stage": "NOT_VERIFIED", "usd_version": None, "stage_sha256": None,
              "native_acquisition": "NOT_RUN", "error": None}
    app = None
    try:
        check_worker(args.output)
        report["filesystem"] = "PASS"
        report["python_kit"] = "FAIL"
        sys.argv[:] = sys.argv[:1]
        from isaacsim import SimulationApp

        app = SimulationApp(KIT_CONFIG)
        report["python_kit"] = "PASS"
        report["usd_version"] = check_runtime(app)
        stage = FRESH / "stage.usda"
        report["stage_sha256"] = sha256(stage.read_bytes()).hexdigest()
        report["usd_imports"] = report["authored_stage"] = "PASS"

        from capture import on_native_capture

        report["native_acquisition"] = "FAIL"
        out = args.output / "capture"
        out.mkdir()
        shutil.copyfile(stage, out / stage.name)
        on_native_capture(app, out, args.approval, args.run_id)
        report["native_acquisition"] = "THREE_SLOTS_ADMITTED"
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        traceback.print_exc()
        raise
    finally:
        try:
            if report["filesystem"] == "PASS":
                write_report(args.output, report)
        finally:
            if app is not None:
                app.close()


def check_capture_report(args):
    root = args.output
    payload = (root / "bootstrap.json").read_bytes()
    report = json.loads(payload)
    version = report.get("usd_version")
    stage_hash = sha256((root / "input" / STAGE).read_bytes()).hexdigest()
    expected = {"schema": "M11-SIL-T20/acquisition-v1", "mode": "--acquire",
                "approval": args.approval, "run_id": args.run_id, "uid": 1234, "gid": 1234,
                "filesystem": "PASS", "python_kit": "PASS", "usd_imports": "PASS",
                "authored_stage": "PASS", "usd_version": version, "stage_sha256": stage_hash,
                "native_acquisition": "THREE_SLOTS_ADMITTED", "error": None}
    if report != expected or not isinstance(version, list) or len(version) != 3 or any(
        type(part) is not int or part < 0 for part in version
    ) or payload != (json.dumps(report, sort_keys=True) + "\n").encode():
        raise ValueError(report.get("error") or "incomplete or contradictory capture report")
    completed = json.loads((root / "capture/acquisition.json").read_bytes())
    if completed != {"status": "three_slots_admitted", "run_id": args.run_id}:
        raise ValueError("frozen capture did not admit all three slots")
    log = (root / "worker.log").read_text(errors="replace")
    marker = MARKER + sha256(payload).hexdigest()
    ready = list(READY.finditer(log))
    if (not all(log.count(token) == 1 for token in (MARKER, STARTED, SHUTDOWN))
            or marker not in log.splitlines() or len(ready) != 1
            or not ready[0].start() < min(log.index(marker), log.index(STARTED))
            or max(log.index(marker), log.index(STARTED)) >= log.index(SHUTDOWN)
            or "Traceback (most recent call last):" in log):
        raise ValueError("capture report does not match the worker log and Kit lifecycle")


def verify_host(args):
    root = args.output
    state = json.loads((root / "container-state.json").read_bytes())
    restored = (root / "operational-before.txt").read_bytes() == (root / "operational-after.txt").read_bytes()
    clean_exit = (state["Status"] == "exited" and state["Pid"] == 0 and not state["Running"]
                  and not state["Dead"] and not state["OOMKilled"] and not state["Error"]
                  and state["ExitCode"] == args.attached_exit == 0)
    result = {"exit_code": state["ExitCode"], "attached_exit_code": args.attached_exit,
              "oom_killed": state["OOMKilled"], "exited": state["Status"] == "exited",
              "restored": restored, "clean_exit": clean_exit, "worker_gates_match": False}
    try:
        check_capture_report(args)
    except (OSError, ValueError, AttributeError) as error:
        result["report_error"] = str(error)
    else:
        result["worker_gates_match"] = True
    result["accepted"] = restored and clean_exit and result["worker_gates_match"]
    (root / "host-result.json").write_text(json.dumps(result, sort_keys=True) + "\n")
    return 0 if result["accepted"] else 2


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--approval", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--attached-exit", type=int)
    args = parser.parse_args()
    if not args.approval.strip() or not args.run_id.strip():
        parser.error("approval and run identifier are required")
    if args.attached_exit is None:
        acquire(args)
    else:
        raise SystemExit(verify_host(args))


if __name__ == "__main__":
    main()
