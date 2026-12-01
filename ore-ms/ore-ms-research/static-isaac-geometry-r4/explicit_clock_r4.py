"""Explicit physics steps and zero-delta renders in an isolated clock-only run."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time

from clock_probe_r4 import CLOCK_TYPE, NS, WAIT_S, create_graph, subscribe
from physics_witness_r4 import PostStepLog, count_delta
from recorder import append_record, checkpoint, finite_number, phase, write_json

COUNTERS = ("native_count", "world_count", "manager_count")
TIMES = ("native_time_s", "native_monotonic_s")
ISSUE_TICK, TARGET_TICK = 10, 30
PERIOD_NS, HORIZON_NS = 100_000_000, 2_000_000_000
CADENCE_ID = {
    "milestone": "M11", "phase": "IV", "iteration": "R4", "task_ids": ["INT-17"],
    "starting_commit": "55ab8c9785c8d18905a8ab7648aebab55f2fe718",
}
JOURNALS = ("explicit-brackets.jsonl", "explicit-gates.jsonl", "physics-post-steps.jsonl",
            "clock-raw.jsonl", "clock-diagnostic.jsonl", "clock-configuration.json")


def physics_gate(before, after, expected_delta):
    manager_available = before["manager_count"] is not None or after["manager_count"] is not None
    counters = COUNTERS if manager_available else COUNTERS[:2]
    if (before["invalid_count"] != 0 or after["invalid_count"] != 0
            or any(count_delta(before, after, key) != expected_delta for key in counters)):
        return "PHYSICS_COUNTER_DISAGREEMENT"
    for key in TIMES:
        old, new = before[key], after[key]
        if not (finite_number(old) and finite_number(new) and 0 <= old <= new < 2**31):
            return "INVALID_NATIVE_TIME"
        if (new > old) != bool(expected_delta):
            return "UNEXPECTED_NATIVE_TIME_CHANGE" if expected_delta == 0 else "NATIVE_TIME_DID_NOT_ADVANCE"
    return "PASS"


def graph_gate(before, after, native_time):
    earlier = before["clock"]["graph"] or {}
    graph = after["clock"]["graph"] or {}
    ports = graph.get("ports", {})
    counts = graph.get("counts", {})
    previous_counts = earlier.get("counts", {})
    if graph.get("enabled") is not True or graph.get("exists") is not True:
        return "CLOCK_GRAPH_UNAVAILABLE"
    if not all(type(counts.get(key)) is int and type(previous_counts.get(key)) is int
               and counts[key] > previous_counts[key] for key in ("Tick", "Time", "Publish")):
        return "CLOCK_GRAPH_DID_NOT_EXECUTE"
    if any(ports.get(key) != native_time for key in ("Time.outputs:simulationTime", "Publish.inputs:timeStamp")):
        return "CLOCK_GRAPH_TIME_MISMATCH"
    return "PASS"


def callback_gate(stamps, invalid, expected, prior):
    if invalid or any(a > b for a, b in zip(stamps, stamps[1:])):
        return "INVALID_CLOCK_DATA"
    if any(stamp != expected and stamp != prior for stamp in stamps):
        return "UNEXPECTED_CLOCK_TIMESTAMP"
    return "PASS" if expected in stamps else "NO_MATCHING_CLOCK_CALLBACK"


def publisher_gate(rendered, final):
    def offered(snapshot):
        return [row for row in (snapshot["clock"]["dds"] or {}).get("publishers", [])
                if row["type"] == CLOCK_TYPE]

    publishers = offered(final)
    if len(publishers) != 1 or publishers[0]["compatibility"] != "OK":
        return "CLOCK_PUBLISHER_UNVERIFIED"
    after_render = offered(rendered)
    if after_render and (len(after_render) != 1 or after_render[0]["compatibility"] != "OK"
                         or after_render[0]["gid"] != publishers[0]["gid"]):
        return "CLOCK_PUBLISHER_AMBIGUOUS"
    return "PASS"


def prime_clock(probe, snapshot, resume, render, *, monotonic=time.monotonic):
    """Initialize the lazy clock publisher before a witnessed acquisition."""
    output = probe.output
    startup = output / "clock-startup"
    startup.mkdir()
    probe.output = startup

    def record(boundary):
        value = snapshot()
        append_record(startup / "sequence.jsonl", {"boundary": boundary, **value})
        return value

    def render_inert():
        before = record("before_resume")
        if not before["playing"]:
            resume()
        ready = record("before_render")
        render()
        finished = record("after_render")
        if (not ready["playing"] or physics_gate(before, ready, 0) != "PASS"
                or physics_gate(ready, finished, 0) != "PASS"
                or graph_gate(ready, finished, ready["native_monotonic_s"]) != "PASS"):
            raise RuntimeError("clock startup render did not execute at fixed native physics")
        return finished

    try:
        activated = render_inert()
        deadline = monotonic() + WAIT_S
        while probe.matched_publishers() == 0 and (remaining := deadline - monotonic()) > 0:
            probe.spin(min(.02, remaining))
        matched = record("after_discovery")
        matches = probe.matched_publishers()
        append_record(startup / "sequence.jsonl", {"boundary": "subscription_match", "count": matches})
        if matches != 1 or publisher_gate(activated, matched) != "PASS":
            raise RuntimeError("clock startup did not establish one matched compatible publisher")
        if physics_gate(activated, matched, 0) != "PASS":
            raise RuntimeError("clock startup discovery advanced physics")

        first = len(probe.received)
        rendered = render_inert()
        expected = int(rendered["native_monotonic_s"] * NS)
        deadline = monotonic() + WAIT_S
        while (remaining := deadline - monotonic()) > 0:
            probe.spin(min(.02, remaining))
        final = record("after_delivery")
        status = callback_gate(probe.received[first:], probe.invalid, expected, None)
        append_record(startup / "sequence.jsonl", {"boundary": "delivery_gate",
                      "status": status, "expected_ns": expected, "stamps_ns": probe.received[first:]})
        if (status != "PASS" or physics_gate(rendered, final, 0) != "PASS"
                or publisher_gate(rendered, final) != "PASS"):
            raise RuntimeError(f"clock startup qualification failed: {status}")
    finally:
        probe.output = output

    # Bootstrap packets are retained separately and are never measured epochs.
    probe.received.clear()
    probe.callbacks = 0


def capture_epochs(output, probe, snapshot, resume, step, render, *, monotonic=time.monotonic,
                   cadence=False, native_event=None, single=False):
    accepted = []
    previous_final = None
    if single and cadence:
        raise ValueError("single-bracket and cadence modes are mutually exclusive")
    brackets = range(1, TARGET_TICK + 1) if cadence else (1,) if single else (1, 2)
    for bracket in brackets:
        probe.steps = bracket

        def record(boundary):
            value = snapshot()
            append_record(output / "explicit-brackets.jsonl",
                          {"bracket": bracket, "boundary": boundary, **value})
            return value

        def save_gate(gate, status, **details):
            append_record(output / "explicit-gates.jsonl",
                          {"bracket": bracket, "gate": gate, "status": status, **details})
            return status == "PASS"

        with phase(output, f"clock_bracket_{bracket}"):
            initial = record("before_resume")
            if previous_final is not None and not save_gate(
                    "between_brackets", physics_gate(previous_final, initial, 0)):
                return accepted
            if initial["playing"] is False:
                resume()
            before = record("before_step")
            status = physics_gate(initial, before, 0)
            if status == "PASS" and before["playing"] is not True:
                status = "TIMELINE_NOT_PLAYING"
            if not save_gate("resume_is_inert", status):
                return accepted

            step()
            stepped = record("after_step")
            if not save_gate("explicit_step", physics_gate(before, stepped, 1)):
                return accepted
            if cadence or single or native_event is not None:
                event = native_event()
                witnessed = (event is not None and event["valid"] is True
                             and event["sequence"] == stepped["native_count"]
                             and before["monotonic_ns"] < event["monotonic_ns"] < stepped["monotonic_ns"])
                if not save_gate("native_event", "PASS" if witnessed else "NATIVE_EVENT_UNVERIFIED",
                                 event=event):
                    return accepted
            native_time = stepped["native_monotonic_s"]
            expected = int(native_time * NS)  # Ros2ClockMessageImpl::writeData truncates.
            prior = accepted[-1] if accepted else None
            if prior is not None and expected <= prior:
                save_gate("epoch_order", "CLOCK_EPOCH_DID_NOT_ADVANCE", expected_ns=expected)
                return accepted
            save_gate("epoch_order", "PASS", expected_ns=expected, native_time_s=native_time)

            first = len(probe.received)
            render()
            rendered = record("after_render")
            if not save_gate("render_is_inert", physics_gate(stepped, rendered, 0)):
                return accepted
            if not save_gate("render_graph", graph_gate(stepped, rendered, native_time)):
                return accepted

            deadline = monotonic() + WAIT_S
            status = "NO_MATCHING_CLOCK_CALLBACK"
            polls = 0
            while (remaining := deadline - monotonic()) > 0:
                probe.spin(min(0.02, remaining))
                polls += 1
                status = callback_gate(probe.received[first:], probe.invalid, expected, prior)
                if status not in ("PASS", "NO_MATCHING_CLOCK_CALLBACK"):
                    break
            final = record("after_poll")
            if not save_gate("raw_callbacks", status, poll_count=polls,
                             expected_ns=expected, stamps_ns=probe.received[first:]):
                return accepted
            if not save_gate("poll_is_inert", physics_gate(rendered, final, 0)):
                return accepted
            if not save_gate("final_graph", graph_gate(stepped, final, native_time)):
                return accepted

            if not save_gate("publisher", publisher_gate(rendered, final)):
                return accepted
            accepted.append(expected)
            save_gate("accepted_epoch", "PASS", stamp_ns=expected)
            if cadence and bracket > ISSUE_TICK:
                if not exact_difference(save_gate, "cadence", prior, expected, PERIOD_NS):
                    return accepted
                if bracket == TARGET_TICK:
                    exact_difference(save_gate, "horizon", accepted[ISSUE_TICK - 1], expected, HORIZON_NS)
            previous_final = final
    return accepted


def exact_difference(save_gate, name, first, last, required):
    measured = last - first
    return save_gate(name, "PASS" if measured == required else "NONEXACT_INTERVAL",
                     first_ns=first, last_ns=last, measured_ns=measured, required_ns=required)


def seal_cadence(output):
    """Seal acquisition evidence before native close. Host exit is reviewed separately."""
    payloads = {name: (output / name).read_bytes() for name in JOURNALS if (output / name).is_file()}
    malformed = []

    def records(name):
        try:
            return [json.loads(line) for line in payloads.get(name, b"").splitlines()]
        except (ValueError, UnicodeError):
            malformed.append(name)
            return []

    gates = records("explicit-gates.jsonl")
    epochs = [row for row in gates if row["gate"] == "accepted_epoch"]
    measured = [row["stamp_ns"] for row in epochs if row["bracket"] >= ISSUE_TICK]
    failure = next((row for row in gates if row["status"] != "PASS"), None)
    boundaries = {(row["bracket"], row["boundary"]): row
                  for row in records("explicit-brackets.jsonl")}
    events = records("physics-post-steps.jsonl")
    callbacks = records("clock-raw.jsonl")
    expected_events = [row["event"] for row in gates if row["gate"] == "native_event"
                       and row["status"] == "PASS"]
    required = {"explicit-brackets.jsonl", "explicit-gates.jsonl", "clock-configuration.json"}
    if expected_events:
        required.add("physics-post-steps.jsonl")
    if epochs:
        required.update(("clock-raw.jsonl", "clock-diagnostic.jsonl"))
    missing = sorted(name for name in required if not payloads.get(name))
    complete = not missing and not malformed and all(event in events for event in expected_events)
    callback_gates = {row["bracket"]: row for row in gates if row["gate"] == "raw_callbacks"}
    previous_end = 0
    for epoch in epochs:
        bracket = epoch["bracket"]
        stepped = boundaries.get((bracket, "after_step"), {})
        first = stepped.get("clock", {}).get("callback_count")
        last = boundaries.get((bracket, "after_poll"), {}).get("clock", {}).get("callback_count")
        if (type(first) is not int or type(last) is not int
                or not previous_end == first < last <= len(callbacks)
                or not finite_number(stepped.get("native_monotonic_s"))
                or int(stepped["native_monotonic_s"] * NS) != epoch["stamp_ns"]):
            complete = False
            break
        stamps = [row["sec"] * NS + row["nanosec"] for row in callbacks[first:last]]
        if stamps != callback_gates.get(bracket, {}).get("stamps_ns") or epoch["stamp_ns"] not in stamps:
            complete = False
        previous_end = last
    if failure:
        result = "FAIL" if failure["status"] in {
            "NONEXACT_INTERVAL", "PHYSICS_COUNTER_DISAGREEMENT", "UNEXPECTED_NATIVE_TIME_CHANGE",
            "NATIVE_TIME_DID_NOT_ADVANCE", "CLOCK_EPOCH_DID_NOT_ADVANCE", "CLOCK_GRAPH_TIME_MISMATCH",
            "UNEXPECTED_CLOCK_TIMESTAMP", "INVALID_CLOCK_DATA",
        } else "INCONCLUSIVE"
        if not complete:
            result = "INCONCLUSIVE"
    else:
        finished = ([row["bracket"] for row in epochs] == list(range(1, TARGET_TICK + 1))
                    and len(expected_events) == TARGET_TICK
                    and previous_end == len(callbacks) and gates[-1]["gate"] == "horizon"
                    and measured[-1] - measured[0] == HORIZON_NS
                    and all(b - a == PERIOD_NS for a, b in zip(measured, measured[1:])))
        result = "PASS" if complete and finished else "INCONCLUSIVE"
    write_json(output / "cadence-result.json", {
        **CADENCE_ID, "result": result, "measurement_tick_bounds": [ISSUE_TICK, TARGET_TICK],
        "warmup_epochs_ns": [row["stamp_ns"] for row in epochs if row["bracket"] < ISSUE_TICK],
        "measured_epochs_ns": measured, "first_failed_gate": failure,
        "required_adjacent_difference_ns": PERIOD_NS, "required_endpoint_difference_ns": HORIZON_NS,
        "missing_journals": missing, "malformed_journals": malformed, "evidence_complete": complete,
        "evidence_sha256": {name: sha256(data).hexdigest() for name, data in payloads.items()},
    })


def main(output, stage_file, *, cadence=False):
    with phase(output, "isaac_startup"):
        from isaacsim import SimulationApp
        app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        with phase(output, "clock_setup"):
            from isaacsim.core.api import World
            from isaacsim.core.simulation_manager import SimulationManager
            from isaacsim.core.simulation_manager.impl import acquire_simulation_manager_interface
            from isaacsim.core.utils.extensions import enable_extension
            import omni.physx
            import omni.replicator.core as rep
            import omni.timeline
            import omni.usd

            if not omni.usd.get_context().open_stage(str(stage_file)):
                raise RuntimeError("cannot open the isolated pinned stage")
            app.update()
            world = World(physics_dt=.1, rendering_dt=.1, stage_units_in_meters=1.0)
            witness = PostStepLog(output, omni.physx.get_physx_interface())
            world.reset()
            product = rep.create.render_product("/World/ReceiptCamera", resolution=(33, 25))
            rep.orchestrator.set_capture_on_play(False)
            enable_extension("isaacsim.ros2.bridge")
            app.update()

            import omni.graph.core as og
            import rclpy
            from rosgraph_msgs.msg import Clock

            rclpy.init()
            node = rclpy.create_node("ore_r4_isolated_receipt")
        try:
            with phase(output, "explicit_clock"):
                create_graph(og)
                timeline = omni.timeline.get_timeline_interface()
                probe = subscribe(output, og, timeline, rclpy, node, Clock,
                                  physics_index=lambda: world.current_time_step_index)
                native_manager = acquire_simulation_manager_interface()

                def snapshot():
                    clock = probe.snapshot()
                    events, invalid = witness.counters()
                    return {"clock": clock, "monotonic_ns": time.monotonic_ns(),
                            "native_count": events, "invalid_count": invalid,
                            "world_count": clock.get("physics_step_index"),
                            "manager_count": SimulationManager.get_num_physics_steps(),
                            "native_time_s": SimulationManager.get_simulation_time(),
                            "native_monotonic_s": native_manager.get_simulation_time_monotonic(),
                            "playing": timeline.is_playing(),
                            "auto_update": timeline.is_auto_updating()}

                def resume():
                    timeline.play()
                    timeline.commit()

                def zero_delta_render():
                    rep.orchestrator.step(rt_subframes=1, pause_timeline=True,
                                          delta_time=0.0, wait_for_render=True)

                prime_clock(probe, snapshot, resume, zero_delta_render)
                try:
                    accepted = capture_epochs(
                        output, probe, snapshot, resume, lambda: world.step(render=False),
                        zero_delta_render,
                        cadence=cadence, native_event=witness.latest)
                finally:
                    if cadence:
                        seal_cadence(output)
                if not cadence:
                    write_json(output / "explicit-result.json",
                               {"status": "PASS" if len(accepted) == 2 else "FAIL",
                                "accepted_epochs_ns": accepted})
                checkpoint(output, "diagnostic_receipt", "persisted", render_product=str(product.path))
        finally:
            node.destroy_node()
            rclpy.shutdown()
    finally:
        with phase(output, "shutdown"):
            app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cadence", action="store_true", help="qualify the fixed ticks 10–30")
    args = parser.parse_args()
    main(Path("/capture-output"), Path("/capture-input/stage.usda"), cadence=args.cadence)
