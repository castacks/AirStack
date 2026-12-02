"""Independently verify T10 transport observations and frozen T09 controls."""

import argparse
import hashlib
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "receipt-replay"))
import audit as t09_audit


def check(condition, error):
    if not condition:
        raise ValueError(error)


def read(path):
    return json.loads(path.read_bytes())


def check_event(event, kind, payload):
    keys = {"schema", "event", "host_clock", "host_epoch_sha256", "pid", "observed_ns",
            "size_bytes", "payload_sha256"}
    if kind == "forecast_pipe_write":
        keys.add("write_started_ns")
    check(event.keys() == keys and event["event"] == kind and
          event["schema"] == "m11-sil-t10-host-event.v1" and
          event["host_clock"] == "CLOCK_MONOTONIC", f"wrong event schema for {kind}")
    epoch = event["host_epoch_sha256"]
    check(isinstance(epoch, str) and re.fullmatch(r"[0-9a-f]{64}", epoch), "invalid host epoch")
    for key in keys & {"pid", "observed_ns", "size_bytes", "write_started_ns"}:
        check(type(event[key]) is int and event[key] >= 0, f"invalid {key}")
    check(event["pid"] > 0 and len(payload) > 0 and event["size_bytes"] == len(payload) and
          event["payload_sha256"] == hashlib.sha256(payload).hexdigest(),
          f"wrong payload witness for {kind}")


def verify(folder):
    check({entry.name for entry in folder.iterdir()} ==
          {"INPUT_SHA256SUMS.txt", "acquisition.json", "t09-checks", "transport"},
          "unexpected acquisition evidence layout")
    check((folder / "INPUT_SHA256SUMS.txt").read_bytes() ==
          (HERE / "INPUT_SHA256SUMS.txt").read_bytes(), "changed source pins in evidence")
    gate = read(folder / "acquisition.json")
    check(gate["acquisition_started"] is False and gate["genuine_receipts_submitted"] == 0 and
          gate["verdict"] == "BLOCKED" and gate["fixture"] == "analytic-ray-10m-r1" and
          gate["realization"] == "ray10-001" and gate["horizon_ns"] == 2_000_000_000 and
          gate["missing_producer"] == "shared-clock dual-modality exposure and optical-ray producer" and
          set(gate["missing_events"]) == {"environment_reset_and_update", "rgb_exposure",
                                         "lwir_exposure", "modality_ray_binding",
                                         "fixture_clock_event"},
          "wrong blocked acquisition disposition")

    replay = folder / "t09-checks"
    control_summary = t09_audit.audit(replay)
    transport = folder / "transport"
    check({entry.name for entry in transport.iterdir()} ==
          {"received.csv", "publication.json", "arrival.json"}, "unexpected transport evidence layout")
    published_bytes = (replay / "prefix" / "forecast.csv").read_bytes()
    received_bytes = (transport / "received.csv").read_bytes()
    check(published_bytes == received_bytes, "forecast bytes changed in transport")
    publication = read(transport / "publication.json")
    arrival = read(transport / "arrival.json")
    check_event(publication, "forecast_pipe_write", published_bytes)
    check_event(arrival, "forecast_pipe_eof", received_bytes)
    check(publication["host_epoch_sha256"] == arrival["host_epoch_sha256"],
          "transport processes used different clock epochs")
    check(publication["pid"] != arrival["pid"], "forecast arrival lacks a separate process witness")
    check(publication["write_started_ns"] <= publication["observed_ns"] <= arrival["observed_ns"],
          "transport clock order invalid")
    return {
        "verdict": gate["verdict"],
        "genuine_receipts_submitted": gate["genuine_receipts_submitted"],
        "genuine_modalities_admitted": 0,
        "missing_events": gate["missing_events"],
        "verified_host_transfers": 1,
        "forecast_sha256": publication["payload_sha256"],
        "authored_control_outcomes": control_summary["authored_control_outcomes"],
        "invalid_controls_eligible": control_summary["invalid_controls_eligible"],
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(args.folder), indent=2, sort_keys=True))
