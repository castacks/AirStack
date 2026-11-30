"""CPU-only execution of the fixed cadence protocol and acquisition seal."""
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

from clock_probe_r4 import ClockProbe, NS
from explicit_clock_r4 import capture_epochs, seal_cadence
from recorder import append_record, write_json
from test_explicit_clock import FakeRuntime


class CadenceRuntime(FakeRuntime):
    def __init__(self, output, problem):
        super().__init__(None)
        self.output = output
        self.fault = problem
        self.host_ns = 0
        self.event = None
        self.state["native_time_s"] = self.state["native_monotonic_s"] = 0
        self.wire = ClockProbe(output, lambda: {}, lambda: {}, self.spin,
                               physics_index=lambda: self.state["world_count"])
        write_json(output / "clock-configuration.json", {"kind": "synthetic_test"})

    def snapshot(self):
        state = super().snapshot()
        self.host_ns += 10
        state["monotonic_ns"] = self.host_ns
        state["clock"]["callback_count"] = self.wire.callbacks
        return state

    def step(self):
        super().step()
        tick = self.wire.steps
        native = tick / 10
        if self.fault == "historical_gap":
            if tick < 10:
                native = tick / 100
            else:
                native = [0.4000000059604645, 0.5000000074505806][tick - 10]
        self.state["native_time_s"] = self.state["native_monotonic_s"] = native
        if tick == 11 and self.fault == "counter":
            self.state["manager_count"] -= 1
        if tick == 11 and self.fault == "missing_event":
            return
        self.event = {"sequence": self.state["native_count"], "dt_s": 0.1,
                      "valid": True, "monotonic_ns": self.host_ns + 1}
        append_record(self.output / "physics-post-steps.jsonl", self.event)

    def render(self):
        super().render()
        if self.wire.steps == 11 and self.fault == "stale_only":
            self.pending = self.pending[:1]
        if self.wire.steps == 11 and self.fault == "wrong_mapping":
            self.pending[1] += 1

    def spin(self, timeout):
        self.now += 1
        if self.pending:
            sec, nanosec = divmod(self.pending.pop(0), NS)
            self.wire.callback(SimpleNamespace(clock=SimpleNamespace(sec=sec, nanosec=nanosec)))


class CadenceTests(unittest.TestCase):
    def run_cadence(self, fault=None, *, remove=None, truncate_raw=False):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        output = Path(scratch.name)
        runtime = CadenceRuntime(output, fault)
        capture_epochs(output, runtime.wire, runtime.snapshot, runtime.resume, runtime.step,
                       runtime.render, monotonic=lambda: runtime.now, cadence=True,
                       native_event=lambda: runtime.event)
        if remove:
            (output / remove).unlink()
        if truncate_raw:
            raw = output / "clock-raw.jsonl"
            raw.write_bytes(b"\n".join(raw.read_bytes().splitlines()[:-1]) + b"\n")
        seal_cadence(output)
        return json.loads((output / "cadence-result.json").read_bytes()), runtime, output

    def test_fixed_window_and_lossless_duplicate_and_prior_callbacks(self):
        result, runtime, output = self.run_cadence()
        self.assertEqual(result["result"], "PASS")
        self.assertIsNone(result["first_failed_gate"])
        self.assertEqual(result["warmup_epochs_ns"], list(range(100_000_000, NS, 100_000_000)))
        self.assertEqual(result["measured_epochs_ns"], list(range(NS, 3 * NS + 1, 100_000_000)))
        self.assertEqual(runtime.work.count("step"), 30)
        raw = (output / "clock-raw.jsonl").read_bytes()
        self.assertEqual(len(raw.splitlines()), 89)
        self.assertEqual(result["evidence_sha256"]["clock-raw.jsonl"], sha256(raw).hexdigest())
        gates = [json.loads(line) for line in (output / "explicit-gates.jsonl").read_bytes().splitlines()]
        self.assertEqual(sum(row["gate"] == "cadence" for row in gates), 20)
        self.assertEqual(gates[-1]["gate"], "horizon")
        self.assertEqual(gates[-1]["measured_ns"], 2 * NS)

    def test_historical_gap_fails_immediately_and_preserves_both_epochs(self):
        result, runtime, _ = self.run_cadence("historical_gap")
        self.assertEqual(result["result"], "FAIL")
        self.assertEqual(result["measured_epochs_ns"], [400000005, 500000007])
        self.assertEqual(result["first_failed_gate"]["bracket"], 11)
        self.assertEqual(result["first_failed_gate"]["measured_ns"], 100000002)
        self.assertEqual(runtime.work.count("step"), 11)

    def test_stale_only_and_incorrect_wire_mapping_stop(self):
        for fault, status, result in (
            ("stale_only", "NO_MATCHING_CLOCK_CALLBACK", "INCONCLUSIVE"),
            ("wrong_mapping", "UNEXPECTED_CLOCK_TIMESTAMP", "FAIL"),
        ):
            with self.subTest(fault=fault):
                sealed, runtime, _ = self.run_cadence(fault)
                self.assertEqual(sealed["result"], result)
                self.assertEqual(sealed["first_failed_gate"]["status"], status)
                self.assertEqual(sealed["measured_epochs_ns"], [NS])
                self.assertEqual(runtime.work.count("step"), 11)

    def test_missing_witness_or_counter_failure_prevents_render(self):
        for fault, status in (("missing_event", "NATIVE_EVENT_UNVERIFIED"),
                              ("counter", "PHYSICS_COUNTER_DISAGREEMENT")):
            with self.subTest(fault=fault):
                result, runtime, _ = self.run_cadence(fault)
                self.assertEqual(result["first_failed_gate"]["status"], status)
                self.assertEqual(runtime.work.count("render"), 10)

    def test_missing_or_truncated_journals_block_pass(self):
        for options in ({"remove": "physics-post-steps.jsonl"}, {"truncate_raw": True}):
            with self.subTest(options=options):
                result, _, _ = self.run_cadence(**options)
                self.assertEqual(result["result"], "INCONCLUSIVE")
                self.assertFalse(result["evidence_complete"])
