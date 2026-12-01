"""Exercise lazy publisher discovery with independently fixed physics."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from explicit_clock_r4 import prime_clock
from recorder import append_record
from test_explicit_clock import FakeRuntime


class StartupRuntime(FakeRuntime):
    def __init__(self, output, problem=None):
        super().__init__(problem)
        self.wire.output = output
        self.wire.callbacks = 0
        self.wire.matched_publishers = self.matched
        self.wire.spin = self.deliver
        self.discovery_spins = 0
        self.matched_at_render = []

    def matched(self):
        return int(self.discovery_spins >= 1 and self.problem != "never_match")

    def snapshot(self):
        value = super().snapshot()
        if not self.matched():
            value["clock"]["dds"]["publishers"] = []
        return value

    def render(self):
        matched = self.matched()
        self.matched_at_render.append(matched)
        super().render()
        if not matched or self.problem == "no_delivery":
            self.pending.clear()

    def deliver(self, timeout):
        self.discovery_spins += 1
        before = len(self.wire.received)
        super().spin(timeout)
        for stamp in self.wire.received[before:]:
            self.wire.callbacks += 1
            append_record(self.wire.output / "clock-raw.jsonl", {"stamp_ns": stamp})


class ClockStartupTests(unittest.TestCase):
    def test_waits_for_match_before_delivery_render_and_retains_separate_raw_evidence(self):
        with TemporaryDirectory() as directory:
            output = Path(directory)
            runtime = StartupRuntime(output)
            prime_clock(runtime.wire, runtime.snapshot, runtime.resume, runtime.render,
                        monotonic=lambda: runtime.now)
            self.assertEqual(runtime.matched_at_render, [0, 1])
            self.assertEqual(runtime.state["native_count"], 3)
            self.assertEqual(runtime.wire.received, [])
            self.assertEqual(runtime.wire.callbacks, 0)
            self.assertEqual(runtime.wire.output, output)
            self.assertIn("300000000", (output / "clock-startup/clock-raw.jsonl").read_text())
            self.assertFalse((output / "clock-raw.jsonl").exists())

    def test_discovery_alone_does_not_pass(self):
        with TemporaryDirectory() as directory:
            runtime = StartupRuntime(Path(directory), "no_delivery")
            with self.assertRaisesRegex(RuntimeError, "NO_MATCHING_CLOCK_CALLBACK"):
                prime_clock(runtime.wire, runtime.snapshot, runtime.resume, runtime.render,
                            monotonic=lambda: runtime.now)

    def test_no_match_or_unintended_physics_fails_closed(self):
        for problem in ("never_match", "extra_step"):
            with self.subTest(problem=problem), TemporaryDirectory() as directory:
                runtime = StartupRuntime(Path(directory), problem)
                with self.assertRaises(RuntimeError):
                    prime_clock(runtime.wire, runtime.snapshot, runtime.resume, runtime.render,
                                monotonic=lambda: runtime.now)
                self.assertEqual(len(runtime.matched_at_render), 1)
