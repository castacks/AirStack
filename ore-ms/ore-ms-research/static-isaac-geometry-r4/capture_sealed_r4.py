"""Capture-side assembly for one sealed, stationary clock-to-geometry receipt."""
import time

from clock_geometry_r4 import SEALED_EVIDENCE, receipt, reference, sealed_epochs, verify_bundle
from explicit_clock_r4 import JOURNALS, capture_epochs, physics_gate, seal_cadence
from readiness import acquire, evaluate
from recorder import append_record, checkpoint, phase, write_json
from review_r4 import decode, digest, observation, validate_controls

RENDER_SETTINGS = {"delta_time": 0.0, "rt_subframes": 1, "pause_timeline": True, "wait_for_render": True}
CAPTURE_ID = {
    "milestone": "M11", "phase": "IV", "iteration": "R4", "task_ids": ["INT-17"],
    "starting_commit": "0489d4543ff45f1e15544004b7d5c368f093ca3e",
}


def capture_controls(output, fixture, position_target, render_pair, resolve_time, store_frame):
    previous = None
    try:
        for distance in fixture["reference_control_axial_m"]:
            name = f"control-{distance}"
            position_target(distance)
            folder = output / name
            folder.mkdir()
            with phase(output, name):
                frame = acquire(folder, render_pair, resolve_time)
                ref = reference(frame.association["depth_reference"])
                if previous is not None and ref <= previous:
                    raise ValueError("stale surveyed control reference")
                previous = ref
                store_frame(folder, frame)
                validate_controls(output, fixture, (distance,))
    finally:
        position_target(fixture["target_center_m"][1])


def capture_sealed(output, fixture, lock, lock_sha, *, probe, snapshot, resume, step,
                   native_event, render_pair, resolve_time, store_frame, query_tf, render_product,
                   monotonic=time.monotonic, synthetic=False):
    """Acquire endpoints within the existing cadence brackets, then seal a receipt bundle."""
    kind, _ = receipt.read_lock(lock, lock_sha, fixture)
    receipt.require(kind == ("synthetic_test" if synthetic else "isaac_capture"), "capture lock kind not allowed")
    controls = validate_controls(output, fixture)
    receipt.require([row["comparisons"][0]["axial_m"] for row in controls]
                    == receipt.read_json(lock)["control_axial_m"], "surveyed controls disagree with capture lock")

    names = {fixture["issue_tick"]: "issue", fixture["target_tick"]: "target"}
    bindings = {"render_settings": RENDER_SETTINGS}
    poses, geometry = {}, {}
    previous_ref = None
    last_snapshot = None

    def observe():
        nonlocal last_snapshot
        last_snapshot = snapshot()
        return last_snapshot

    def render():
        nonlocal previous_ref
        stepped = last_snapshot  # The cadence protocol calls render immediately after recording after_step.
        depth, instances, received_at = render_pair(**RENDER_SETTINGS)
        prior = previous_ref
        previous_ref = depth.reference if depth.reference == instances.reference else None
        name = names.get(probe.steps)
        if name is None:
            return
        folder = output / name
        folder.mkdir()
        journal = folder / "readiness.jsonl"
        append_record(journal, {"attempt": 1, "status": "STARTED"})
        status, details, frame = evaluate(depth, instances, resolve_time)
        if frame is None:
            append_record(journal, {"attempt": 1, "status": status, **details})
            raise ValueError(f"{name} writer pair rejected: {status}")
        frame.association["attempt"] = 1
        frame.association["writer_receipts_monotonic_ns"] = list(received_at)
        append_record(journal, {"attempt": 1, "status": status, **details, "association": frame.association})
        current = frame.association["depth_reference"]
        receipt.require(prior is not None and reference(current) > reference(list(prior)),
                        f"{name} writer reference is stale or has no prior watermark")
        receipt.require(all(type(stamp) is int and stamp > stepped["monotonic_ns"] for stamp in received_at),
                        f"{name} writer delivery predates the witnessed render or is missing")
        native = frame.association["rendering_time_s"]
        receipt.require(native == stepped["native_time_s"],
                        f"{name} writer reference resolves to a different native time")
        bindings[name] = {"tick": probe.steps, "native_event_sequence": stepped["native_count"],
                          "writer_receipt_monotonic_ns": max(received_at), "render_product": render_product,
                          "previous_reference": list(prior), "reference": current,
                          "resolved_sim_time_s": native}
        poses[name] = store_frame(folder, frame)
        geometry[name] = decode(folder, fixture)
        _, survey, pose, _, _ = geometry[name]
        receipt.require(survey["vertices_m"][0][1] == fixture["target_center_m"][1],
                        "endpoint survey or camera evidence disagrees")
        receipt.pose(pose, fixture)

    try:
        captured = capture_epochs(output, probe, observe, resume, step, render, cadence=True,
                                  native_event=native_event, monotonic=monotonic)
    finally:
        seal_cadence(output)
        write_json(output / "endpoint-bindings.json", bindings)
    if len(captured) != fixture["target_tick"]:
        failure = receipt.read_json(output / "cadence-result.json")["first_failed_gate"]
        reason = failure["status"] if failure else "incomplete acquisition"
        raise ValueError(f"cadence stopped: {reason}")

    def pin(name):
        return {"path": name, "sha256": digest(output / name)}

    stamps, _ = sealed_epochs(output, {name: pin(name) for name in JOURNALS}, fixture)
    period = fixture["tick_period_ns"]
    receipt.require(all(b - a == period for a, b in zip(stamps, stamps[1:])),
                    "observed epochs do not meet the frozen cadence")
    before_tf = last_snapshot
    observations = {}
    for (tick, name), stamp in zip(names.items(), (stamps[0], stamps[-1]), strict=True):
        folder = output / name
        with phase(output, f"{name}_exact_tf"):
            tf = query_tf(poses[name], stamp)
            write_json(folder / "tf.json", tf)
            receipt.require(tf["requested_stamp_ns"] == tf["stamp_ns"] == stamp,
                            "TF request or response is not at the accepted epoch")
            receipt.require(physics_gate(before_tf, observe(), 0) == "PASS",
                            "unexpected physics advancement during TF")
            receipt.require(before_tf["clock"]["callback_count"] == last_snapshot["clock"]["callback_count"],
                            "clock callback delivered outside the sealed cadence")
            _, survey, pose, intrinsics, samples = geometry[name]
            write_json(folder / "survey.json", {**survey, "simulation_clock_ns": stamp})
            observations[name] = observation(fixture, tick, stamp, pose, intrinsics, samples, tf)
            write_json(output / f"{name}.json", observations[name])

    write_json(output / "receipt.json", {
        "schema_version": 1, "kind": kind, "lock_sha256": lock_sha,
        "depth_annotator": "distance_to_image_plane",
        "clock": {"source": "IsaacReadSimulationTime:/clock",
                  "epoch_ns": stamps[0] - fixture["issue_tick"] * period,
                  "period_ns": period, "samples_ns": stamps},
        **observations, "files": {"clock": pin("clock-raw.jsonl"),
                                  "issue": pin("issue.json"), "target": pin("target.json")},
    })
    files = {name: pin(name) for name in sorted(SEALED_EVIDENCE)}
    candidate = output / "candidate-manifest.json"
    write_json(candidate, files)
    manifest_sha = digest(candidate)
    result = verify_bundle(candidate, manifest_sha, lock, lock_sha, synthetic=synthetic)
    candidate.replace(output / "manifest.json")
    checkpoint(output, "sealed_sequence", "captured", manifest_sha256=manifest_sha)
    write_json(output / "producer-result.json", {**CAPTURE_ID, "result": "PASS",
               "scope": "worker_receipt_admission", "kind": kind,
               "manifest_sha256": manifest_sha, "receipt": result})
    return result
