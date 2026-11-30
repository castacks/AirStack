"""Offline trace-contract validator; no operational backend or authority source.

Successful audit means supplied records satisfy ordering, never that a platform
actually performed the operations. Raw backend/PID/cgroup evidence is live-only.
"""
from initial_prefix import PROTECTED_DAEMON, PROTECTED_WORKFLOW, PROTECTED_ROBOT

PROTECTED_CONTAINERS = {PROTECTED_ROBOT,
                        '0520ce17bc8e2f1a6734dcf189e5c2c98d45666b62780ba97f13a2a91ffda574'}

PHASES = ("held", "isolated", "staged", "released", "captured", "terminate_requested",
          "terminated", "original_files_verified", "original_started", "original_observed")


def audit(events):
    if not events:
        raise ValueError("EMPTY")
    first = events[0]
    identity = (first.get("workflow_uuid"), first.get("daemon_id"))
    if not all(identity) or identity[0] == PROTECTED_WORKFLOW or identity[1] == PROTECTED_DAEMON:
        raise ValueError("UNBOUND_OR_PROTECTED_TARGET")
    phases = []
    previous = -1
    stop_time = None
    stop_ids = None
    for event in events:
        if (event.get("workflow_uuid"), event.get("daemon_id")) != identity:
            raise ValueError("TARGET_CHANGED")
        now = event.get("monotonic_ns")
        if not isinstance(now, int) or isinstance(now, bool) or now < previous:
            raise ValueError("CLOCK_ORDER")
        if event.get("clock_id") != first.get("clock_id") or not event.get("clock_id"):
            raise ValueError("CLOCK_DOMAIN")
        previous = now
        phase = event.get("phase")
        if phase == "critical_stop":
            if event is not events[-1]:
                raise ValueError("NO_RETRY_AFTER_CRITICAL_STOP")
            return {"outcome": "INCOMPLETE_CRITICAL_STOP", "restored": False}
        expected = PHASES[len(phases)] if len(phases) < len(PHASES) else None
        if phase != expected:
            raise ValueError("SEQUENCE")
        if phase == "held" and (event.get("OSMO_AIRSTACK_UP") != "false" or event.get("AUTOLAUNCH") != "false"):
            raise ValueError("HOLD_NOT_ENFORCED")
        if phase == "staged" and event.get("verified_package") is not True:
            raise ValueError("UNVERIFIED_STAGE")
        if phase == "terminate_requested":
            if event.get("mechanism") != "isolated_container_SIGKILL" or not event.get("container_ids"):
                raise ValueError("UNSUPPORTED_STOP")
            ids = event['container_ids']
            if not isinstance(ids, list) or len(ids) != 2 or len(set(ids)) != 2 or PROTECTED_CONTAINERS.intersection(ids):
                raise ValueError('UNSAFE_CONTAINER_SET')
            stop_time = now
            stop_ids = event["container_ids"]
        if phase == "terminated":
            if now - stop_time > 3_000_000_000 or event.get("all_processes_absent") is not True:
                raise ValueError("STOP_LIMIT_OR_ABSENCE")
            if event.get("container_ids") != stop_ids:
                raise ValueError("CONTAINER_IDENTITY_CHANGED")
        if phase == "original_files_verified" and event.get("all_hashes_match") is not True:
            raise ValueError("RESTORATION_BYTES")
        if phase == "original_observed" and (event.get("matched_mapping_present") is not False or event.get("state_reported") is not True):
            raise ValueError("RESTORATION_RUNTIME_UNVERIFIED")
        phases.append(phase)
    return {"outcome": "CONTRACT_COMPLETE" if tuple(phases) == PHASES else "INCOMPLETE",
            "restored": tuple(phases) == PHASES}
