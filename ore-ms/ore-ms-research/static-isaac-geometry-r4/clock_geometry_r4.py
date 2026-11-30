"""Offline review of witnessed R4 clock epochs and their geometry receipt."""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
for directory in ("static-isaac-receipt", "static-isaac-recorder-r2", "static-isaac-annotator-r3"):
    sys.path.insert(0, str(HERE.parent / directory))

import verify as receipt
from explicit_clock_r4 import JOURNALS, NS, callback_gate, graph_gate, physics_gate, publisher_gate
from readiness import ASSOCIATION_SOURCE
from review_r4 import decode, validate_controls

IDENTIFIERS = {
    "milestone": "M11", "phase": "IV", "iteration": "R4", "task_ids": ["INT-17"],
    "starting_commit": "3b49dde724841fe3c91ad53423f7d76f9a28060a",
}
BOUNDARIES = ("before_resume", "before_step", "after_step", "after_render", "after_poll")
GEOMETRY_FILES = ("frame.json", "survey.json", "depth.f32le", "instances.u32le")
GEOMETRY_EVIDENCE = {"receipt.json", *(f"{name}/{file}"
                     for name in ("control-5", "control-15", "issue", "target") for file in GEOMETRY_FILES),
                     "issue/tf.json", "target/tf.json"}
EVIDENCE = GEOMETRY_EVIDENCE | {"brackets.json", "physics-post-steps.json", "clock-raw.json"}
SEALED_EVIDENCE = GEOMETRY_EVIDENCE | set(JOURNALS) | {"cadence-result.json", "endpoint-bindings.json"}


def gate(status):
    receipt.require(status == "PASS", status)


def clock_stamp(row):
    sec, ns = receipt.integer(row["sec"]), receipt.integer(row["nanosec"])
    receipt.require(ns < NS, "invalid ROS clock nanoseconds")
    return sec * NS + ns


def review_epochs(brackets, events, callbacks, fixture, *, first_tick=None):
    issue = fixture["issue_tick"]
    first_tick = issue if first_tick is None else first_tick
    ticks = range(first_tick, fixture["target_tick"] + 1)
    receipt.require(len(brackets) == len(events) == len(ticks), "incomplete physics or clock evidence")
    stamps = []
    previous = None
    offset = 0
    for bracket, event, tick in zip(brackets, events, ticks, strict=True):
        receipt.require(receipt.integer(bracket["tick"]) == tick, "unexpected observation tick")
        initial, before, stepped, rendered, final = [bracket[key] for key in BOUNDARIES]
        times = [receipt.integer(snapshot["monotonic_ns"]) for snapshot in
                 (initial, before, stepped, rendered, final)]
        receipt.require(times == sorted(set(times)), "invalid operation bracket")
        if previous is not None:
            receipt.require(previous["monotonic_ns"] < times[0], "overlapping operation brackets")
            gate(physics_gate(previous, initial, 0))
        gate(physics_gate(initial, before, 0))
        receipt.require(before["playing"] is True, "timeline not playing for explicit step")
        gate(physics_gate(before, stepped, 1))
        receipt.require(event["valid"] is True and receipt.number(event["dt_s"]) > 0
                        and receipt.integer(event["sequence"]) == stepped["native_count"]
                        and times[1] < receipt.integer(event["monotonic_ns"]) < times[2],
                        "native event does not match the explicit step")
        gate(physics_gate(stepped, rendered, 0))
        gate(physics_gate(rendered, final, 0))
        receipt.require(bracket["render_settings"] == {
            "delta_time": 0, "rt_subframes": 1, "pause_timeline": True, "wait_for_render": True,
        }, "unexpected render settings")
        native = stepped["native_monotonic_s"]
        gate(graph_gate(stepped, rendered, native))
        gate(graph_gate(stepped, final, native))
        gate(publisher_gate(rendered, final))
        observed_end = receipt.integer(bracket["callback_end"])
        receipt.require(bracket["callback_start"] == offset < observed_end <= len(callbacks),
                        "missing or unassigned ROS callbacks")
        expected = int(native * NS)  # Same truncation as the pinned ROS bridge.
        prior = stamps[-1] if stamps else None
        receipt.require(expected > 0 and (prior is None or expected > prior), "clock epoch did not advance")
        gate(callback_gate(callbacks[offset:observed_end], [], expected, prior))
        stamps.append(expected)
        offset, previous = observed_end, final
    receipt.require(offset == len(callbacks), "unassigned ROS callbacks")
    stamps = stamps[issue - first_tick:]
    receipt.require(stamps[-1] - stamps[0] == receipt.adapter.HORIZON_NS,
                    "observed endpoints are not exactly two seconds apart")
    return stamps


def journal(path):
    with path.open("rb") as stream:
        for line in stream:
            receipt.require(line.endswith(b"\n"), "truncated acquisition journal")
            yield json.loads(line)


def sealed_epochs(root, files, fixture):
    """Join the worker's sealed raw journals without using its reported verdict or epochs."""
    seal = receipt.read_json(root / "cadence-result.json")["evidence_sha256"]
    receipt.require(seal == {name: files[name]["sha256"] for name in JOURNALS},
                    "cadence seal does not match the pinned journal hashes")
    bindings = receipt.read_json(root / "endpoint-bindings.json")
    receipt.keys(bindings, "issue", "target", "render_settings")
    rows = list(journal(root / "explicit-brackets.jsonl"))
    ticks = range(1, fixture["target_tick"] + 1)
    receipt.require([(row["bracket"], row["boundary"]) for row in rows] ==
                    [(tick, boundary) for tick in ticks for boundary in BOUNDARIES],
                    "incomplete or misordered cadence brackets")
    brackets = []
    for tick in ticks:
        start = (tick - 1) * len(BOUNDARIES)
        snapshots = dict(zip(BOUNDARIES, rows[start:start + len(BOUNDARIES)], strict=True))
        brackets.append({
            **snapshots, "tick": tick, "render_settings": bindings["render_settings"],
            "callback_start": receipt.integer(snapshots["after_step"]["clock"]["callback_count"]),
            "callback_end": receipt.integer(snapshots["after_poll"]["clock"]["callback_count"]),
        })
    events = list(journal(root / "physics-post-steps.jsonl"))
    initial = receipt.integer(brackets[0]["before_resume"]["native_count"])
    final = receipt.integer(brackets[-1]["after_poll"]["native_count"])
    receipt.require([receipt.integer(event["sequence"]) for event in events] == list(range(1, final + 1)),
                    "incomplete or misordered native event journal")
    for event in events[:initial]:
        receipt.require(event["valid"] is True and receipt.number(event["dt_s"]) > 0
                        and receipt.integer(event["monotonic_ns"]) < brackets[0]["before_resume"]["monotonic_ns"],
                        "setup event lies outside the verified setup prefix")
    callbacks = list(map(clock_stamp, journal(root / "clock-raw.jsonl")))
    stamps = review_epochs(brackets, events[initial:], callbacks, fixture, first_tick=1)
    endpoints = []
    for name, tick in (("issue", fixture["issue_tick"]), ("target", fixture["target_tick"])):
        bracket = brackets[tick - 1]
        binding = bindings[name]
        receipt.require(receipt.integer(binding["tick"]) == tick
                        and receipt.integer(binding["native_event_sequence"]) == bracket["after_step"]["native_count"],
                        "endpoint evidence does not identify its witnessed step")
        receipt.require(bracket["after_step"]["monotonic_ns"]
                        < receipt.integer(binding["writer_receipt_monotonic_ns"])
                        < bracket["after_render"]["monotonic_ns"],
                        "endpoint writer receipt lies outside its render bracket")
        endpoints.append({**bracket, "frame": binding})
    return stamps, endpoints


def reference(value):
    receipt.require(isinstance(value, list) and len(value) == 2, "missing native render reference")
    numerator, denominator = map(receipt.integer, value)
    receipt.require(denominator > 0, "invalid native render reference")
    return Fraction(numerator, denominator)


def review_endpoint(folder, fixture, bracket, stamp, observation, *, sealed=False):
    frame, survey, pose, intrinsics, pixels = decode(folder, fixture)
    association = frame["frame_association"]
    render = bracket["frame"]
    raw_ref = association["depth_reference"]
    ref = reference(raw_ref)
    receipt.require(association["source"] == ASSOCIATION_SOURCE
                    and raw_ref == association["instance_reference"] == render["reference"]
                    and ref > reference(render["previous_reference"])
                    and frame["render_product"] == render["render_product"],
                    "depth and instance-ID do not share a fresh render reference")
    native = association["rendering_time_s"]
    receipt.require(receipt.number(native) == frame["rendering_time_s"]
                    == render["resolved_sim_time_s"] == bracket["after_step"]["native_time_s"],
                    "native render reference resolves to a different simulation time")
    receipt.require(survey["simulation_clock_ns"] == stamp and survey["vertices_m"][0][1] == 10
                    and frame["camera_prim"] == fixture["camera_prim"]
                    and frame["depth_annotator"] == "distance_to_image_plane",
                    "endpoint survey or camera evidence disagrees")
    if sealed:
        receipt.require(receipt.number(survey["pose_native_time_s"]) == native,
                        "survey pose was not sampled at the witnessed native time")
        arrivals = association.get("writer_receipts_monotonic_ns")
        if arrivals is not None:
            receipt.require(len(arrivals) == 2
                            and all(bracket["after_step"]["monotonic_ns"] < receipt.integer(at)
                                    for at in arrivals)
                            and max(arrivals) == render["writer_receipt_monotonic_ns"],
                            "writer receipt timestamps do not match the witnessed render bracket")
    tf = receipt.read_json(folder / "tf.json")
    receipt.require(receipt.integer(tf["requested_stamp_ns"]) == receipt.integer(tf["stamp_ns"]) == stamp,
                    "missing exact-time TF request or response")
    transform = {"stamp_ns": stamp, "parent": tf["parent"], "child": tf["child"],
                 "pose": {key: tf[key] for key in ("origin_m", "optical_to_stage")}}
    receipt.require(tf["published"] == transform, "TF lacks the exact stamped source transform")
    receipt.require(observation["tf"] == transform and observation["pose"] == pose
                    and observation["camera_info"]["intrinsics"] == intrinsics
                    and observation["pixels"] == pixels, "receipt disagrees with raw geometry or TF")
    return ref


def verify_bundle(manifest, manifest_sha, lock, lock_sha, *, synthetic=False):
    receipt.require(receipt.digest(manifest.read_bytes()) == manifest_sha, "evidence manifest digest mismatch")
    root = manifest.parent.resolve()
    files = receipt.read_json(manifest)
    sealed = "cadence-result.json" in files
    receipt.verified_files(files, root, SEALED_EVIDENCE if sealed else EVIDENCE)
    receipt.require(all(name == item["path"] for name, item in files.items()), "unexpected evidence paths")
    fixture = receipt.read_json(receipt.FIXTURE)
    document = receipt.read_json(root / "receipt.json")
    if sealed:
        stamps, endpoints = sealed_epochs(root, files, fixture)
        receipt.require(document["files"]["clock"] == files["clock-raw.jsonl"],
                        "frozen receipt clock does not reference the sealed raw journal")
    else:
        brackets = receipt.read_json(root / "brackets.json")
        events = receipt.read_json(root / "physics-post-steps.json")
        callbacks = list(map(clock_stamp, receipt.read_json(root / "clock-raw.json")))
        stamps = review_epochs(brackets, events, callbacks, fixture)
        endpoints = brackets[0], brackets[-1]
    period = fixture["tick_period_ns"]
    receipt.require(all(b - a == period for a, b in zip(stamps, stamps[1:])),
                    "observed epochs do not meet the frozen cadence")
    receipt.require(stamps == document["clock"]["samples_ns"], "receipt clock differs from observed epochs")
    controls = validate_controls(root, fixture)
    receipt.require([row["comparisons"][0]["axial_m"] for row in controls]
                    == receipt.read_json(lock)["control_axial_m"], "surveyed controls disagree with capture lock")
    issue = review_endpoint(root / "issue", fixture, endpoints[0], stamps[0], document["issue"], sealed=sealed)
    target = review_endpoint(root / "target", fixture, endpoints[1], stamps[-1], document["target"], sealed=sealed)
    receipt.require(target > issue, "reused or reordered endpoint render reference")
    return receipt.verify(root / "receipt.json", lock, lock_sha, synthetic=synthetic)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("lock", type=Path)
    parser.add_argument("--manifest-sha256", required=True)
    parser.add_argument("--lock-sha256", required=True)
    parser.add_argument("--synthetic", action="store_true")
    args = parser.parse_args()
    try:
        verified = verify_bundle(args.manifest, args.manifest_sha256, args.lock, args.lock_sha256,
                                 synthetic=args.synthetic)
    except (ValueError, OSError, KeyError, TypeError, IndexError, AttributeError) as error:
        print(json.dumps({**IDENTIFIERS, "result": "FAIL", "error": str(error)}))
        return 1
    print(json.dumps({**IDENTIFIERS, "result": "PASS", "receipt": verified}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
