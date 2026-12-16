"""Explicit T87 issue provider using the unchanged M08 bank and posterior machinery."""
import json
import sys

import numpy as np

from likelihood import DOMAIN, TOP, log_mass
from qualify import ROOT

sys.path.insert(0, str(ROOT / "m08"))
from predict import CONFIG, GRID, bank, marginals, weights

ISSUE_FIELDS = {"id", "domain", "support", "end_ns", "available_ns", "cutoff_ns", "codes"}
SUPPORT = {"world_frame":"receiver", "origin_m":[0,0,0], "end_m":[10,0,0],
           "first_hit":"target", "pixel_row_col":[12,16]}


def issue_disposition(issue):
    if set(issue) != ISSUE_FIELDS or issue["domain"] != DOMAIN or issue["support"] != SUPPORT:
        return "abstain", "unsupported_domain_or_path"
    times = [issue[key] for key in ("end_ns","available_ns","cutoff_ns")]
    if (not all(type(t) is int for t in times) or
            not 0 <= times[0] <= times[1] <= times[2] or times[2]-times[0] > 20_000_000):
        return "abstain", "invalid_issue_clock"
    codes = issue["codes"]
    if (not isinstance(codes, list) or len(codes) != 4 or
            any(c is not None and (type(c) is not int or not 0 <= c <= TOP) for c in codes)):
        return "abstain", "invalid_codes"
    if all(c is None or c in (0,TOP) for c in codes):
        return "prior_fallback", "no_admissible_codes"
    return "eligible", ""


def update(logs, paths):
    if len(logs) != len(GRID) or not np.isfinite(logs).all() or np.ptp(logs) == 0:
        return (), 0., "noninformative_likelihood"
    mass, ess = weights(logs, (p[0] for p in paths))
    if ess < CONFIG["ess_min"]:
        return (), ess, "latent_particles_insufficient"
    return mass, ess, ""


def condition(issue):
    state, reason = issue_disposition(issue)
    if state == "abstain":
        return {"status": state, "reason": reason}
    paths, orders = bank(CONFIG["tau_s"], CONFIG["sigma"])
    prior = (1/len(paths),)*len(paths)
    logs, ess = (), 0.
    mass = ()
    if state == "eligible":
        logs = log_mass(issue["codes"], np.array(GRID)).tolist()
        mass, ess, reason = update(logs, paths)
    posterior = mass or prior
    return {"status": "conditioned" if mass else "prior_fallback", "reason": reason,
            "conditioning_ess": ess, "mass": posterior, "logs": logs,
            "burden_samples": list(marginals(paths, orders, posterior, "joint")),
            "prior_burden_samples": list(marginals(paths, orders, prior, "joint"))}


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--provider", required=True, choices=[DOMAIN])
    parser.add_argument("issue", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = condition(json.loads(args.issue.read_bytes()))
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
