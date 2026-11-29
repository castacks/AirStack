"""Offline restoration decision aid, with no process, ROS or filesystem APIs.

R38 exposed a premature restoration marker: an original process with SIGINT
pending was treated as restored because its PID still existed. This pure policy
cannot deploy anything and does not change the released R37 package.
"""
def next_step(*, identity_verified, stop_requested, process_alive,
              original_launch_attempts, service_ready, native_launched=False,
              native_terminal=False):
    if not identity_verified:
        return 'STOP_IDENTITY_UNVERIFIED'
    if stop_requested and process_alive:
        return 'PENDING_EXIT_NOT_RESTORED_NO_DUPLICATE_START'
    if not process_alive:
        if original_launch_attempts:
            return 'STOP_ORIGINAL_RESTORE_FAILED_NO_RETRY'
        return 'FIRST_ORIGINAL_SERVER_RESTORE_ONLY'
    if not service_ready:
        return 'SERVER_NOT_VERIFIED_DO_NOT_START_NATIVE'
    if native_terminal:
        return 'REPORT_TERMINAL_NATIVE_NO_RESET_OR_EXTRA_START'
    if not native_launched:
        return 'FIRST_ORIGINAL_NATIVE_RESTORE_ONLY'
    return 'VERIFY_ORIGINAL_HASHES_ENV_AND_SAFETY'

def capture_allowed(*, critical_stop_seen, normal_stop_completed):
    return normal_stop_completed and not critical_stop_seen
