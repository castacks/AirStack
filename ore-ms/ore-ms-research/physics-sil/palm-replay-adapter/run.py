"""Run the pinned PALM transport controls with offline USD or separately authorized Kit."""
import argparse
from copy import deepcopy
from hashlib import sha256
import json
import os
from pathlib import Path
import subprocess
import sys

from contract import Rejected, clock_epoch, encode, now, read_fixture, reference

HERE = Path(__file__).resolve().parent


def flush_record(path, record):
    temporary = path.with_suffix(".tmp")
    with temporary.open("xb") as output:
        output.write(encode(record))
        output.flush()
        os.fsync(output.fileno())
    temporary.rename(path)
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


def receive(packet, fixture_path, epoch, send_ns):
    env = {key: os.environ[key] for key in ("LD_LIBRARY_PATH", "PATH") if key in os.environ}
    result = subprocess.run(
        [sys.executable, "-IB", str(HERE / "consumer.py"), str(fixture_path)],
        input=packet, capture_output=True, check=True, close_fds=True, cwd="/tmp", env=env, timeout=5,
    )
    reply = json.loads(result.stdout)
    parsed = json.loads(packet)
    if (
        bytes.fromhex(reply["payload_hex"]) != packet
        or reply["payload_sha256"] != sha256(packet).hexdigest()
        or reply["observed_header"] != parsed["header"]
        or reply["observed_fields"] != parsed["fields"]
        or reply["ordinal"] != parsed["header"]["ordinal"]
        or reply["pid"] == os.getpid()
        or reply["epoch_sha256"] != epoch
        or not send_ns <= reply["arrival_ns"] <= reply["sealed_ns"] <= now()
        or reply["issue_sealed"] != (reply["ordinal"] < 2)
        or reply["premature_target_access_denied"] != (reply["ordinal"] == 0)
    ):
        raise RuntimeError("consumer receipt mismatch")
    return reply


def controls(fixture):
    a = reference(fixture, 0)
    b = reference(fixture, 1)
    mixed = deepcopy(b)
    for key in ("words", "node_sha256"):
        mixed["fields"]["s_yz"][key] = a["fields"]["s_yz"][key]
    swapped = deepcopy(b)
    u, v = (swapped["fields"][name] for name in ("u_yz", "v_yz"))
    u["words"], v["words"] = v["words"], u["words"]
    misaligned = deepcopy(b)
    misaligned["fields"]["v_yz"]["points"] = deepcopy(b["fields"]["s_yz"]["points"])
    missing = deepcopy(b)
    del missing["fields"]["w_yz"]
    return [
        ("stale", a, "revision_order"), ("mixed", mixed, "payload"), ("swapped", swapped, "payload"),
        ("misaligned", misaligned, "coordinates"), ("missing", missing, "field_roster"),
    ]


class Bracket:
    def __init__(self, tick, update, events):
        self.tick, self.update, self.events = tick, update, events

    def complete(self, attached_ns):
        self.events.clear()
        previous = self.tick()
        self.update()
        returned_ns = now()
        current = self.tick()
        if current != previous + 1 or len(self.events) != 1:
            raise RuntimeError("invalid Kit/update bracket")
        post_ns = self.events[0]
        if not attached_ns <= post_ns <= returned_ns:
            raise RuntimeError("invalid post-update event ordering")
        return {"update_before": previous, "update_after": current,
                "post_update_ns": post_ns, "update_return_ns": returned_ns}


def exercise(stage_access, bracket, fixture_path, output, mode, approval):
    from observer import observe
    from verifier import approve
    from writer import attach

    fixture = read_fixture(fixture_path)
    epoch = clock_epoch()
    records = []
    completed = False
    try:
        for ordinal in range(3):
            release_ns = now()
            if records and not records[-1]["acknowledged_ns"] <= release_ns:
                raise RuntimeError("early fixture release")
            candidate = reference(fixture, ordinal)
            attempt = {"case": f"revision_{ordinal}", "expected_ordinal": ordinal, "release_ns": release_ns}
            records.append(attempt)
            layer = attach(stage_access(), candidate)
            attempt["attached_ns"] = now()
            attempt.update(bracket.complete(attempt["attached_ns"]))
            attempt["observation"] = observe(stage_access())
            attempt["read_ns"] = now()
            packet = approve(attempt["observation"], fixture, ordinal, layer.identifier)
            attempt["send_ns"] = now()
            attempt["receipt"] = receive(packet, fixture_path, epoch, attempt["send_ns"])
            attempt["acknowledged_ns"] = now()
            print(f"T37 {attempt['case']} RECEIVED {attempt['receipt']['payload_sha256']}", flush=True)

        for name, candidate, rejection in controls(fixture):
            attempt = {"case": name, "expected_ordinal": 1}
            records.append(attempt)
            layer = attach(stage_access(), candidate)
            attempt["attached_ns"] = now()
            attempt.update(bracket.complete(attempt["attached_ns"]))
            try:
                attempt["observation"] = observe(stage_access())
                approve(attempt["observation"], fixture, 1, layer.identifier)
            except Rejected as error:
                attempt["rejection"] = str(error)
                if str(error) != rejection:
                    raise
                print(f"T37 {name} REJECTED {rejection}", flush=True)
            else:
                raise RuntimeError(f"invalid {name} control passed verification")
            finally:
                attempt["read_ns"] = now()
        completed = True
    finally:
        flush_record(output, {"mode": mode, "approval": approval, "epoch_sha256": epoch,
                              "completed": completed, "attempts": records})


def offline(output, fixture_path):
    from pxr import Usd

    stage = Usd.Stage.Open(str(HERE / "stage.usda"))
    stage.SetInterpolationType(Usd.InterpolationTypeHeld)
    events = []
    tick = 0

    def update():
        nonlocal tick
        tick += 1
        events.append(now())

    exercise(lambda: stage, Bracket(lambda: tick, update, events),
             fixture_path, output, "offline_usd_mock_ticks", None)


def live(output, fixture_path, approval):
    app = None
    subscription = None
    try:
        from isaacsim.simulation_app import SimulationApp

        app = SimulationApp({"headless": True, "hide_ui": True, "disable_viewport_updates": True,
                             "multi_gpu": False, "max_gpu_count": 1, "create_new_stage": False},
                            experience="/isaac-sim/apps/isaacsim.exp.base.python.kit")
        import omni.kit.app
        import omni.usd
        from pxr import Usd

        if tuple(Usd.GetVersion()) != (0, 24, 5):
            raise RuntimeError("unexpected loaded OpenUSD version")
        context = omni.usd.get_context()
        stage_path = HERE / "stage.usda"
        if not context.open_stage(str(stage_path)):
            raise RuntimeError("cannot open the sealed scratch stage")
        stage = context.get_stage()
        if not stage or Path(stage.GetRootLayer().realPath) != stage_path:
            raise RuntimeError("wrong stage in the active Kit context")
        stage.SetInterpolationType(Usd.InterpolationTypeHeld)
        kit = omni.kit.app.get_app()
        events = []
        subscription = kit.get_post_update_event_stream().create_subscription_to_pop(
            lambda _event: events.append(now()), name="T37 completed app update witness"
        )
        exercise(context.get_stage, Bracket(kit.get_update_number, app.update, events),
                 fixture_path, output, "live_kit", approval)
        print(f"T37_DURABLE_SHA256 {sha256(output.read_bytes()).hexdigest()}", flush=True)
    finally:
        subscription = None
        if app is not None:
            app.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("offline", "live"))
    parser.add_argument("fixture", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--approval")
    args = parser.parse_args()
    if args.output.exists() or args.output.with_suffix(".tmp").exists():
        parser.error("the output path must be new")
    if args.mode == "offline":
        offline(args.output.resolve(), args.fixture.resolve())
    elif args.approval:
        live(args.output.resolve(), args.fixture.resolve(), args.approval)
    else:
        parser.error("live execution requires separate authorization")
