"""Record one witnessed zero-delta writer render and review its raw evidence."""
import argparse
from collections.abc import Mapping
import json
from pathlib import Path
import time

from capture_sealed_r4 import RENDER_SETTINGS
from clock_geometry_r4 import BOUNDARIES, clock_stamp, journal, reference
from explicit_clock_r4 import (JOURNALS, NS, callback_gate, capture_epochs, graph_gate,
                               physics_gate, publisher_gate)
from recorder import HEIGHT, WIDTH, finite_number, has_target_depth, write_artifact, write_json
from review_r4 import digest, load

IDENTIFIERS = {"milestone": "M11", "phase": "IV", "iteration": "R4", "task_ids": ["INT-17"],
               "starting_commit": "04ad8270627d46cd00f9b345a58f1406c3bf37f7"}
ARTIFACTS = (*JOURNALS, "writer-packets.json", "writer-depth.raw", "writer-instances.raw",
             "control-15/frame.json", "control-15/readiness.jsonl",
             "control-15/depth.f32le", "control-15/instances.u32le")


def capture_single_writer(output, *, probe, snapshot, resume, step, native_event,
                          render_pair, resolve_time, render_product, monotonic=time.monotonic):
    watermark = load(output / "control-15/frame.json")["frame_association"]["depth_reference"]

    def render():
        depth, instances, arrivals = render_pair(**RENDER_SETTINGS)
        packets = {}
        for name, packet, arrival in zip(("depth", "instances"), (depth, instances), arrivals, strict=True):
            data = packet.array
            native_time = None
            resolver_error = None
            if packet.reference is not None:
                try:
                    measured = resolve_time(packet.reference)
                    if finite_number(measured) and measured >= 0:
                        native_time = measured
                except Exception as error:
                    resolver_error = type(error).__name__
            if data is not None:
                write_artifact(output / f"writer-{name}.raw", data.tobytes())
            details = {"reference": packet.reference, "arrival_monotonic_ns": arrival,
                       "resolved_native_time_s": native_time, "resolver_error": resolver_error,
                       "shape": list(data.shape) if data is not None else None,
                       "dtype": data.dtype.str if data is not None else None}
            if name == "instances":
                labels = packet.labels
                if isinstance(labels, str):
                    try:
                        labels = json.loads(labels)
                    except ValueError:
                        labels = None
                details["labels"] = {str(k): v for k, v in labels.items()} if isinstance(labels, Mapping) else None
            packets[name] = details
        write_json(output / "writer-packets.json", {"watermark": watermark, "render_product": render_product,
                   "render_settings": RENDER_SETTINGS, "packets": packets})

    try:
        capture_epochs(output, probe, snapshot, resume, step, render, native_event=native_event,
                       monotonic=monotonic, single=True)
    finally:
        write_json(output / "writer-seal.json",
                   {name: digest(output / name) for name in ARTIFACTS if (output / name).is_file()})


def review(output):
    hashes = load(output / "writer-seal.json")
    if not hashes.keys() <= set(ARTIFACTS) or not all(digest(output / path) == pin for path, pin in hashes.items()):
        raise ValueError("acquisition hash mismatch")

    def result(status, gate, **details):
        return {**IDENTIFIERS, "result": status, "gate": gate, "acquisition_sha256": hashes, **details}

    if "explicit-brackets.jsonl" not in hashes:
        return result("INCONCLUSIVE", "missing sealed counter journal")
    rows = list(journal(output / "explicit-brackets.jsonl"))
    found = [(row["bracket"], row["boundary"]) for row in rows]
    if found != [(1, name) for name in BOUNDARIES[:len(rows)]]:
        return result("INCONCLUSIVE", "invalid operation bracket")
    steps = {row["boundary"]: row for row in rows}
    ordered = [row["monotonic_ns"] for row in rows]
    if ordered != sorted(set(ordered)):
        return result("INCONCLUSIVE", "unordered boundary timestamps")
    for first, last, delta in zip(BOUNDARIES[:-1], BOUNDARIES[1:], (0, 1, 0, 0), strict=True):
        if last not in steps:
            break
        status = physics_gate(steps[first], steps[last], delta)
        if status != "PASS":
            return result("FAIL", status, boundary=last)
    if len(rows) != len(BOUNDARIES):
        return result("INCONCLUSIVE", "missing operation boundaries")
    if not {"physics-post-steps.jsonl", "writer-packets.json", "control-15/frame.json"} <= hashes.keys():
        return result("INCONCLUSIVE", "missing sealed native writer evidence")
    _, before, stepped, rendered, final = rows
    events = [row for row in journal(output / "physics-post-steps.jsonl")
              if before["monotonic_ns"] < row["monotonic_ns"] < stepped["monotonic_ns"]]
    if (len(events) != 1 or events[0]["valid"] is not True
            or events[0]["sequence"] != stepped["native_count"]
            or not finite_number(events[0]["dt_s"]) or events[0]["dt_s"] <= 0):
        return result("INCONCLUSIVE", "native post-step event is unverified")

    packet_evidence = load(output / "writer-packets.json")
    prior = load(output / "control-15/frame.json")
    watermark = packet_evidence["watermark"]
    if (packet_evidence["render_settings"] != RENDER_SETTINGS
            or watermark != prior["frame_association"]["depth_reference"]
            or watermark != prior["frame_association"]["instance_reference"]
            or packet_evidence["render_product"] != prior["render_product"]):
        return result("INCONCLUSIVE", "watermark or render configuration is unverified")
    depth, ids = (packet_evidence["packets"][name] for name in ("depth", "instances"))
    if depth["reference"] is None or ids["reference"] is None:
        return result("INCONCLUSIVE", "missing native writer reference", packets=packet_evidence)
    native_ref = reference(depth["reference"])
    if depth["reference"] != ids["reference"]:
        return result("FAIL", "mismatched writer references", packets=packet_evidence)
    if native_ref <= reference(watermark):
        return result("FAIL", "stale writer reference", packets=packet_evidence)
    if not all(type(packet["arrival_monotonic_ns"]) is int
               and stepped["monotonic_ns"] < packet["arrival_monotonic_ns"] < rendered["monotonic_ns"]
               for packet in (depth, ids)):
        return result("INCONCLUSIVE", "writer callback outside witnessed render", packets=packet_evidence)
    times = [packet["resolved_native_time_s"] for packet in (depth, ids)]
    if any(t is None for t in times):
        return result("INCONCLUSIVE", "native resolver did not return a timestamp", packets=packet_evidence)
    if times != [stepped["native_time_s"]] * 2:
        return result("FAIL", "native timestamp disagrees with witnessed step",
                      witnessed_native_time_s=stepped["native_time_s"], packets=packet_evidence)
    if hashes.keys() != set(ARTIFACTS):
        return result("INCONCLUSIVE", "incomplete acquisition seal")
    depth_bytes = (output / "writer-depth.raw").read_bytes()
    ids_bytes = (output / "writer-instances.raw").read_bytes()
    if (depth["shape"] != [HEIGHT, WIDTH] or ids["shape"] not in ([HEIGHT, WIDTH], [HEIGHT, WIDTH, 1])
            or depth["dtype"] != "<f4" or ids["dtype"] != "<u4"
            or len(depth_bytes) != HEIGHT * WIDTH * 4 or len(ids_bytes) != len(depth_bytes)
            or not isinstance(ids["labels"], dict) or not has_target_depth(depth_bytes, ids_bytes, ids["labels"])):
        return result("INCONCLUSIVE", "incomplete or unusable raw geometry packets", packets=packet_evidence)

    stamp = int(stepped["native_monotonic_s"] * NS)
    callbacks = [clock_stamp(row) for row in journal(output / "clock-raw.jsonl")]
    clock_status = (graph_gate(stepped, rendered, stepped["native_monotonic_s"]),
                    graph_gate(stepped, final, stepped["native_monotonic_s"]),
                    callback_gate(callbacks, [], stamp, None), publisher_gate(rendered, final))
    if clock_status != ("PASS",) * 4 or final["clock"]["callback_count"] != len(callbacks):
        return result("INCONCLUSIVE", "ROS clock evidence is unverified", clock_status=clock_status)
    return result("PASS", "native writer association", packets=packet_evidence,
                  witnessed_native_time_s=stepped["native_time_s"], ros_stamp_ns=stamp,
                  raw_clock_callback_count=len(callbacks), native_event=events[0])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    try:
        report = review(args.evidence)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as error:
        report = {**IDENTIFIERS, "result": "INCONCLUSIVE", "gate": str(error)}
    print(json.dumps(report, indent=2, allow_nan=False))
