"""Deterministic regression of the actual R38 shutdown/restoration ordering."""
import unittest
from restoration_policy import next_step,capture_allowed
class RestorationRegression(unittest.TestCase):
    def decision(self,**changes):
        args=dict(identity_verified=True,stop_requested=True,process_alive=True,
                  original_launch_attempts=0,service_ready=False)
        args.update(changes)
        return next_step(**args)
    def test_observed_slow_exit_is_never_restored(self):
        # At t+3s the original still exists, but has received SIGINT.
        self.assertEqual(self.decision(),'PENDING_EXIT_NOT_RESTORED_NO_DUPLICATE_START')
    def test_later_exit_permits_only_first_original_server_start(self):
        self.assertEqual(self.decision(process_alive=False),'FIRST_ORIGINAL_SERVER_RESTORE_ONLY')
    def test_failed_restore_is_not_retried(self):
        self.assertEqual(self.decision(process_alive=False,original_launch_attempts=1),'STOP_ORIGINAL_RESTORE_FAILED_NO_RETRY')
    def test_native_waits_for_server_admission(self):
        self.assertEqual(self.decision(stop_requested=False,original_launch_attempts=1),'SERVER_NOT_VERIFIED_DO_NOT_START_NATIVE')
    def test_server_verified_allows_first_native_restore(self):
        self.assertEqual(self.decision(stop_requested=False,original_launch_attempts=1,service_ready=True),'FIRST_ORIGINAL_NATIVE_RESTORE_ONLY')
    def test_observed_terminal_native_does_not_allow_second_start(self):
        self.assertEqual(self.decision(stop_requested=False,original_launch_attempts=1,service_ready=True,native_launched=True,native_terminal=True),'REPORT_TERMINAL_NATIVE_NO_RESET_OR_EXTRA_START')
    def test_unknown_identity_prevents_action(self):
        self.assertEqual(self.decision(identity_verified=False),'STOP_IDENTITY_UNVERIFIED')
    def test_critical_watchdog_stop_can_never_resume_capture(self):
        self.assertFalse(capture_allowed(critical_stop_seen=True,normal_stop_completed=True))
        self.assertFalse(capture_allowed(critical_stop_seen=True,normal_stop_completed=False))
    def test_stop_deadline_failure_never_starts_capture(self):
        self.assertFalse(capture_allowed(critical_stop_seen=False,normal_stop_completed=False))
if __name__=='__main__':
    unittest.main(verbosity=2)
