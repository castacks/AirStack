"""Record a local forecast transfer after the 10 m acquisition preflight stops."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
PREDECESSOR = HERE.parent / "receipt-replay"
SCHEMA = "m11-sil-t10-host-event.v1"


def digest(payload):
    return hashlib.sha256(payload).hexdigest()


def write(path, value):
    path.write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def now():
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC)


def event(kind, payload, observed_ns):
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    namespace = os.readlink("/proc/self/ns/time")
    return {
        "schema": SCHEMA, "event": kind, "host_clock": "CLOCK_MONOTONIC",
        "host_epoch_sha256": digest(f"{boot}/{namespace}".encode()),
        "pid": os.getpid(), "observed_ns": observed_ns,
        "size_bytes": len(payload), "payload_sha256": digest(payload),
    }


def receive(folder):
    # The witness receives bytes through a pipe. It has no model or fixture inputs.
    payload = sys.stdin.buffer.read()
    arrival_ns = now()
    (folder / "received.csv").write_bytes(payload)
    write(folder / "arrival.json", event("forecast_pipe_eof", payload, arrival_ns))


def observe_transfer(source, folder):
    folder.mkdir()
    payload = source.read_bytes()
    command = [sys.executable, "-IB", str(HERE / "record.py"), "receive", str(folder)]
    with subprocess.Popen(command, stdin=subprocess.PIPE, cwd=folder) as witness:
        with witness.stdin as pipe:
            started_ns = now()
            if pipe.write(payload) != len(payload):
                raise OSError("short forecast publication")
            pipe.flush()
            completed_ns = now()
        try:
            if witness.wait(timeout=10) != 0:
                raise RuntimeError("independent forecast witness failed")
        except subprocess.TimeoutExpired:
            witness.kill()
            raise
    publication = event("forecast_pipe_write", payload, completed_ns)
    publication["write_started_ns"] = started_ns
    write(folder / "publication.json", publication)


def run(folder):
    pins = (HERE / "INPUT_SHA256SUMS.txt").read_bytes()
    for line in pins.decode().splitlines():
        expected, relative = line.split(maxsplit=1)
        if digest((RESEARCH / relative).read_bytes()) != expected:
            raise ValueError(f"changed T09 input {relative}")

    sys.path.insert(0, str(PREDECESSOR))
    import replay as t09

    t09.verify_sources()
    folder.mkdir()
    (folder / "INPUT_SHA256SUMS.txt").write_bytes(pins)
    write(folder / "acquisition.json", {
        "fixture": "analytic-ray-10m-r1", "realization": "ray10-001",
        "horizon_ns": 2_000_000_000, "verdict": "BLOCKED",
        "acquisition_started": False,
        "genuine_receipts_submitted": 0,
        "missing_producer": "shared-clock dual-modality exposure and optical-ray producer",
        "missing_events": ["environment_reset_and_update", "rgb_exposure", "lwir_exposure",
                           "modality_ray_binding", "fixture_clock_event"],
    })
    # T09 regenerates the frozen source row and runs the frozen parser controls.
    t09.run(folder / "t09-checks")
    observe_transfer(folder / "t09-checks" / "prefix" / "forecast.csv", folder / "transport")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("run", "receive"))
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    if args.operation == "run":
        run(args.folder.resolve())
    else:
        receive(args.folder.resolve())
