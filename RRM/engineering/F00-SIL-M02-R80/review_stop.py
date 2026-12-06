"""Offline review of independently collected stop receipts; takes no actions."""
import argparse
import json
from math import isfinite
from pathlib import Path


def review(row):
    bound = row.get("approved_bound_s")
    request = row.get("request_s")
    acknowledgment = row.get("acknowledgment_s")
    absence = row.get("descendant_absence_s")
    timing = (bound, request, acknowledgment, absence)
    if not all(type(v) in (int, float) and isfinite(v) for v in timing):
        return "HOLD_UNVERIFIED"
    if bound <= 0 or not request <= acknowledgment <= absence < request + bound:
        return "CRITICAL_HOLD_TIMING"
    if not all(row.get(key) is True for key in (
        "operator_ack_observed", "descendant_absence_observed", "target_generation_matches",
        "independent_monitor_continuous", "approved_bound_basis_verified",
    )):
        return "HOLD_UNVERIFIED"
    return "CONTAINMENT_OBSERVED_RESTORATION_HELD"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("receipts", type=Path)
    args = parser.parse_args()
    result = review(json.loads(args.receipts.read_text()))
    print(result)
    return 0 if result == "CONTAINMENT_OBSERVED_RESTORATION_HELD" else 2


if __name__ == "__main__":
    raise SystemExit(main())
