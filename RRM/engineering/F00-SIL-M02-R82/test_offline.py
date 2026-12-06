"""Containment fixtures use fake container events and only owned inert subprocesses."""
from dataclasses import replace
from pathlib import Path
import subprocess
import tempfile
from time import monotonic_ns
import unittest

from containment import Context, Generation, IMAGES, Journal, Plan
from release import State
from test_release import ReleaseTests


class PlanTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.inbox = self.path / "inbox"
        self.inbox.mkdir()
        self.events = []
        self.monitor, self.robot, self.sim = [
            Generation(role, char * 64, "10", f"/fixture/{role}", IMAGES[role])
            for char, role in (("a", "monitor"), ("b", "robot"), ("c", "simulator"))
        ]
        self.ctx = Context("synthetic-workflow", "synthetic-daemon", "d" * 64, "rrm-r72",
                           (self.monitor, self.robot, self.sim))
        self.plan = Plan(self.ctx, self.inbox, self.path, self.record, monitor_gap_ns=20)

    def record(self, kind, now, **data):
        self.events.append((kind, now, data))

    def prepare(self):
        self.assertTrue(self.plan.coverage(1, self.monitor))
        self.assertTrue(self.plan.observe_pre_start(2, self.ctx, operational_started=False))

    def request(self, **changes):
        args = dict(live=self.ctx, approved_bound_ns=10, bound_basis="synthetic fixture only")
        return self.plan.request(3, **{**args, **changes})

    def test_monitor_before_dependencies(self):
        self.assertFalse(self.plan.dependencies(0, healthy=True))
        self.assertFalse(self.plan.observe_pre_start(0, self.ctx, operational_started=False))
        self.prepare()
        self.assertTrue(self.plan.dependencies(2, healthy=True))
        self.assertEqual([event[0] for event in self.events],
                         ["monitor_heartbeat", "monitor_established_before_graph", "dependency_scope_observed"])

    def test_monitor_observed_after_existing_graph_is_not_prestart(self):
        self.plan.coverage(1, self.monitor)
        self.assertFalse(self.plan.observe_pre_start(2, self.ctx, operational_started=True))
        self.assertEqual(self.plan.reason, "MONITOR_START_ORDER_UNVERIFIED")

    def test_monitor_failure_prevents_release(self):
        self.prepare()
        self.plan.tick(21)
        self.assertFalse(self.plan.dependencies(22, healthy=True))
        self.assertTrue((self.inbox / "abort").is_file())

    def test_dependency_loss_prevents_release(self):
        self.prepare()
        self.assertTrue(self.plan.dependencies(2, healthy=True))
        self.assertFalse(self.plan.dependencies(3, healthy=False))
        self.assertEqual(self.plan.reason, "DEPENDENCY_HEALTH_LOST")

    def test_before_stage_d_veto_and_exact_stop_targets(self):
        self.prepare()
        self.assertEqual(set(self.request()), {self.robot.container, self.sim.container})
        self.assertTrue((self.inbox / "abort").is_file())
        self.assertFalse(self.plan.dependencies(4, healthy=True))

    def test_simulator_only_scope_excludes_monitor(self):
        self.ctx = replace(self.ctx, generations=(self.monitor, self.sim))
        self.plan = Plan(self.ctx, self.inbox, self.path, self.record, monitor_gap_ns=20)
        self.prepare()
        self.assertEqual(self.request(), (self.sim.container,))

    def test_reported_stop_is_not_acknowledgment_or_absence(self):
        self.prepare()
        self.request()
        self.plan.reported(4, exit_code=0)
        self.plan.absence(5, {self.robot: True, self.sim: True})
        self.assertEqual(self.plan.state, "STOP_PENDING")

    def test_monitor_survives_both_verified_stops(self):
        self.prepare()
        self.request()
        self.plan.acknowledgment(4, self.robot)
        self.plan.coverage(5, self.monitor)
        self.plan.acknowledgment(6, self.sim)
        self.plan.absence(7, {self.robot: True, self.sim: True})
        self.assertEqual(self.plan.state, "STOP_PENDING")
        self.plan.coverage(8, self.monitor)
        self.assertEqual(self.plan.state, "CONTAINED")
        self.assertTrue((self.inbox / "abort").is_file())

    def test_stop_timeout_and_missing_acknowledgment(self):
        self.prepare()
        self.request()
        self.plan.reported(4, exit_code=0)
        self.plan.tick(13)
        self.assertEqual(self.plan.reason, "STOP_ACCEPTANCE_DEADLINE")
        self.plan.acknowledgment(14, self.robot)
        self.assertEqual(self.plan.state, "CRITICAL_HOLD")

    def test_no_bound_no_stop_plan(self):
        self.prepare()
        self.assertEqual(self.request(approved_bound_ns=None), ())
        self.assertEqual(self.plan.reason, "STOP_BOUND_UNVERIFIED")

    def test_recorder_failure_preserves_veto(self):
        self.prepare()
        def failed(*args, **kwargs):
            raise OSError("synthetic disk failure")
        self.plan.record = failed
        self.assertEqual(self.request(), ())
        self.assertTrue((self.inbox / "abort").is_file())
        self.assertEqual(self.plan.reason, "RECORDER_FAILED")

    def test_duplicate_request_refused(self):
        self.prepare()
        self.assertTrue(self.request())
        self.assertEqual(self.request(), ())
        self.assertEqual(sum(kind == "stop_requested" for kind, _, _ in self.events), 1)

    def test_restart_without_restoration_uses_existing_inhibit(self):
        self.prepare()
        self.request()
        self.plan = Plan(self.ctx, self.inbox, self.path, self.record, monitor_gap_ns=20)
        self.plan.coverage(1, self.monitor)
        self.assertFalse(self.plan.observe_pre_start(2, self.ctx, operational_started=False))
        self.assertEqual(self.request(), ())

    def test_partial_shutdown_and_surviving_descendant(self):
        self.prepare()
        self.request()
        self.plan.acknowledgment(4, self.robot)
        self.plan.absence(5, {self.robot: True, self.sim: False})
        self.assertEqual(self.plan.state, "STOP_PENDING")
        self.plan.acknowledgment(6, self.sim)
        self.plan.absence(7, {self.robot: False, self.sim: True})
        self.plan.tick(13)
        self.assertEqual(self.plan.state, "CRITICAL_HOLD")

    def test_monitor_loss_during_containment(self):
        self.prepare()
        self.request(approved_bound_ns=30)
        self.plan.acknowledgment(4, self.robot)
        self.plan.acknowledgment(5, self.sim)
        self.plan.absence(21, {self.robot: True, self.sim: True})
        self.assertEqual(self.plan.reason, "MONITOR_HEARTBEAT_GAP")

    def test_configuration_mismatch_is_refused(self):
        self.prepare()
        self.assertEqual(self.request(live=replace(self.ctx, configuration="e" * 64)), ())
        self.assertEqual(self.plan.reason, "REQUEST_REFUSED: TARGET_BINDING_MISMATCH")

    def test_wrong_acknowledgment_generation_is_refused(self):
        self.prepare()
        self.request()
        self.plan.acknowledgment(4, replace(self.robot, start="11"))
        self.assertEqual(self.plan.reason, "WRONG_ACK_GENERATION")

    def test_same_process_tree_cannot_be_qualified_as_independent(self):
        self.ctx = replace(self.ctx, generations=(self.monitor, replace(self.sim, cgroup="/fixture/monitor/nested")))
        self.plan = Plan(self.ctx, self.inbox, self.path, self.record, monitor_gap_ns=20)
        self.plan.coverage(1, self.monitor)
        self.assertFalse(self.plan.observe_pre_start(2, self.ctx, operational_started=False))
        self.assertEqual(self.plan.reason, "OVERLAPPING_CGROUPS")

    def test_inert_child_fixture_only(self):
        children = {}
        try:
            children["monitor"] = subprocess.Popen(["/bin/sleep", "10"])
            clock = monotonic_ns
            recorder = Journal(self.path, self.ctx, "inert-fixture-only")
            self.plan = Plan(self.ctx, self.inbox, self.path, recorder, monitor_gap_ns=2_000_000_000)
            self.plan.coverage(clock(), self.monitor)
            self.assertTrue(self.plan.observe_pre_start(clock(), self.ctx, operational_started=False))
            for role in ("robot", "simulator"):
                children[role] = subprocess.Popen(["/bin/sleep", "10"])
            targets = self.plan.request(clock(), live=self.ctx, approved_bound_ns=2_000_000_000,
                                        bound_basis="inert fixture timeout only")
            self.assertEqual(set(targets), {self.robot.container, self.sim.container})
            for generation in (self.robot, self.sim):
                child = children[generation.role]
                child.terminate()  # Exactly this fixture-owned sleep.
                child.wait(timeout=1)
                self.plan.acknowledgment(clock(), generation)
                self.assertIsNone(children["monitor"].poll())
                self.plan.coverage(clock(), self.monitor)
            self.plan.absence(clock(), {g: children[g.role].poll() is not None for g in (self.robot, self.sim)})
            self.plan.coverage(clock(), self.monitor)
            self.assertEqual(self.plan.state, "CONTAINED")
            self.assertIsNone(children["monitor"].poll())
        finally:
            for child in children.values():
                if child.poll() is None:
                    child.terminate()
                    child.wait(timeout=1)


class R81IntegrationTests(unittest.TestCase):
    def setUp(self):
        # Reuse only the synthetic signer and episode setup, not the earlier suite.
        ReleaseTests.setUpClass()
        self.addCleanup(ReleaseTests.doClassCleanups)
        self.fixture = ReleaseTests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)

    def veto_from_outside(self, fixture):
        monitor = Generation("monitor", "a" * 64, "10", "/fixture/monitor", IMAGES["monitor"])
        context = Context("synthetic", "synthetic", "a" * 64, "rrm-r72", (monitor,))
        Plan(context, fixture.inbox, fixture.directory, lambda *a, **k: None,
             monitor_gap_ns=20).veto()

    def test_abort_before_signed_authority_is_observed(self):
        f = self.fixture
        f.ready()
        f.publish()
        self.veto_from_outside(f)
        self.assertFalse(f.release.offer())
        self.assertIs(f.release.state, State.ABORTED)

    def test_containment_after_release_invalidates_and_prevents_replay(self):
        f = self.fixture
        f.ready()
        f.publish()
        self.assertTrue(f.release.offer())
        self.veto_from_outside(f)
        self.assertFalse(f.release.consume(True))
        self.assertIs(f.release.state, State.ABORTED)
        self.assertFalse(f.release.offer())
        with self.assertRaises(FileExistsError):
            f.launch("new-episode")

    def test_consumed_authority_cannot_reopen_after_containment(self):
        f = self.fixture
        f.ready()
        f.publish()
        self.assertTrue(f.release.offer())
        self.assertTrue(f.release.consume(True))
        self.veto_from_outside(f)
        self.assertFalse(f.release.current())
        self.assertIs(f.release.state, State.ABORTED)
        self.assertFalse(f.release.consume(True))


if __name__ == "__main__":
    # Avoid rediscovering the imported historic test case.
    suite = unittest.TestSuite(
        unittest.defaultTestLoader.loadTestsFromTestCase(case) for case in (PlanTests, R81IntegrationTests)
    )
    raise SystemExit(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
