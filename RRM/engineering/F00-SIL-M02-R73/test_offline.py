"""Synthetic startup receipts and the retained R72 containment policy."""
from pathlib import Path
import sys
import unittest

from startup_watch import SIGNALS, StartupWatch

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "F00-SIL-M02-R72"))
from stop_policy import State, Trial


class StartupTests(unittest.TestCase):
    def watch(self):
        return StartupWatch(0, startup_s=3, freshness_s=1, duration_s=5)

    def healthy(self, watch, now):
        for signal in SIGNALS:
            watch.observe(now, signal, True, stamp=int(now * 1000))

    def test_waiting_and_delayed_dependencies(self):
        watch = self.watch()
        for now in (0.25, 0.75, 1.25, 1.75):
            watch.observe(now, "monitor", False)
            watch.observe(now, "escalation", True)
            self.assertEqual(watch.state, "PRE_OPERATIONAL")
        self.healthy(watch, 2)
        self.assertEqual(watch.state, "HEALTH_OBSERVED")

    def test_missing_heartbeat_or_dependency_stops(self):
        watch = self.watch()
        watch.tick(1)
        self.assertEqual(watch.reason, "missing_monitor_heartbeat")
        watch = self.watch()
        for now in (0.25, 0.75, 1.25, 1.75, 2.25, 2.75):
            watch.observe(now, "monitor", False)
            watch.observe(now, "escalation", True)
        watch.tick(3)
        self.assertEqual(watch.reason, "startup_dependencies_deadline")

    def test_lost_health_is_latched_and_cannot_auto_recover(self):
        for signal in SIGNALS:
            with self.subTest(signal=signal):
                watch = self.watch()
                self.healthy(watch, 0.5)
                for other in set(SIGNALS) - {signal}:
                    watch.observe(1, other, True, stamp=1000)
                watch.tick(1.5)
                self.assertEqual((watch.state, watch.reason), ("STOP_REQUIRED", f"stale_{signal}"))
                self.healthy(watch, 1.6)
                self.assertEqual(watch.state, "STOP_REQUIRED")

    def test_escalation_stops_before_other_dependencies(self):
        watch = self.watch()
        watch.observe(0.2, "monitor", False)
        watch.observe(0.3, "escalation", False, unsafe=True)
        self.assertEqual(watch.reason, "unsafe_or_lost_escalation")

    def test_duplicate_and_regressing_clock(self):
        watch = self.watch()
        self.healthy(watch, 0.5)
        watch.observe(0.8, "clock", True, stamp=500)
        self.assertEqual(watch.receipts["clock"][0], 0.5)
        watch.observe(0.9, "clock", True, stamp=499)
        self.assertEqual(watch.reason, "regressed_clock")

    def test_healthy_watch_still_expires_at_observation_bound(self):
        watch = self.watch()
        for step in range(1, 10):
            self.healthy(watch, step / 2)
        watch.tick(5)
        self.assertEqual(watch.reason, "observation_deadline")


class ContainmentTests(unittest.TestCase):
    def stop_after_trigger(self, reason):
        watch = StartupWatch(0, 3, 1, 5)
        watch.stop(reason)
        self.assertEqual(watch.state, "STOP_REQUIRED")
        trial = Trial()
        trial.monitor_observed(independent=True, heartbeat_fresh=True)
        trial.release(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
        trial.begin_stop(now=10, bound=3)
        return trial

    def test_pending_then_bounded_positive_acknowledgment(self):
        trial = self.stop_after_trigger("lost_route")
        trial.observe_stop(now=11, monitor_continuous=True, target_matches=True, descendants_absent=False)
        self.assertIs(trial.state, State.STOP_PENDING)
        trial.observe_stop(now=12, monitor_continuous=True, target_matches=True, descendants_absent=True)
        self.assertIs(trial.state, State.CONTAINED)

    def test_missing_late_ack_and_monitor_loss_do_not_recover(self):
        for now, covered, absent in ((13, True, False), (14, True, True), (11, False, True)):
            with self.subTest(now=now, covered=covered, absent=absent):
                trial = self.stop_after_trigger("monitor_lost")
                trial.observe_stop(now=now, monitor_continuous=covered, target_matches=True,
                                   descendants_absent=absent)
                self.assertIs(trial.state, State.CRITICAL_HOLD)
                trial.release(pd_release=True, isolation_verified=True, stop_validated=True, heartbeat_fresh=True)
                trial.request_restoration(new_pd_release=False, absence_reverified=True, monitor_covered=True)
                self.assertIs(trial.state, State.CRITICAL_HOLD)
                trial.request_restoration(new_pd_release=True, absence_reverified=True, monitor_covered=True)
                self.assertIs(trial.state, State.RESTORATION_REVIEW)
                trial.verify_restoration(original_identity=True, fresh_safe_receipts=False)
                self.assertIs(trial.state, State.RESTORATION_REVIEW)
                trial.verify_restoration(original_identity=True, fresh_safe_receipts=True)
                self.assertIs(trial.state, State.RESTORED_OBSERVED)


if __name__ == "__main__":
    unittest.main()
