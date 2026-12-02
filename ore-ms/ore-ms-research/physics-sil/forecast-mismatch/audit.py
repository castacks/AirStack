"""Reconstruct the T06 score and target checks from serialized evidence."""
import argparse
from collections import defaultdict
import csv
import json
import math
from pathlib import Path
from statistics import fmean
import tempfile

import numpy as np

from study import CASE_IDS, FEATURES, PLAN, add_native_import_paths, issue, verify_lock, verify_sources, write_csv


def audit(root):
    verify_sources()
    verify_lock(root)
    add_native_import_paths()
    from dynamics import burden
    from scores import crps, quantile

    results = json.loads((root / "results.json").read_text())
    with (root / "forecasts.csv").open() as stream:
        forecasts = list(csv.DictReader(stream))
    with (root / "labels.csv").open() as stream:
        labels = list(csv.DictReader(stream))
    with (root / "case-scores.csv").open() as stream:
        scores = list(csv.DictReader(stream))
    with (root / "states.npy").open("rb") as stream:
        states = np.load(stream, allow_pickle=False)

    tol = PLAN["target_equation_tolerance"]
    count = PLAN["audit_cases"]
    worst = defaultdict(float)
    for i in range(count):
        forecast = forecasts[i]
        label = labels[i]
        assert forecast["realization"] == label["realization"] == str(CASE_IDS[i])
        draws = sorted(json.loads(forecast["burden_samples"]))
        pair_separation = fmean(abs(x - y) for x in draws for y in draws) / 2
        for arm, regime in enumerate(PLAN["tau_s"]):
            observed = float(label[regime])
            predicted = burden(tuple(states[arm + 2, i]), PLAN["horizon_s"])
            worst["target_projection"] = max(worst["target_projection"], abs(observed - predicted))
            direct = fmean(abs(y - observed) for y in draws) - pair_separation
            row = scores[arm * PLAN["cases"] + i]
            assert (row["regime"], row["realization"]) == (regime, str(CASE_IDS[i]))
            point = float(row["crps"])
            worst["direct_crps"] = max(worst["direct_crps"], abs(direct - point))
            worst["native_crps"] = max(worst["native_crps"], abs(crps(draws, observed) - point))
            lo, hi = [quantile(draws, p) for p in PLAN["quantiles"]]
            worst["native_width"] = max(worst["native_width"], abs(hi - lo - float(row["width"])))
            assert bool(float(row["covered"])) == (lo <= observed <= hi)

    assert max(worst.values()) < tol
    cuts = PLAN["stratum_edges"]
    strata = {row["realization"]: "low" if float(row["issue_burden"]) < cuts[0]
              else "high" if float(row["issue_burden"]) >= cuts[1] else "middle" for row in labels}
    groups = defaultdict(list)
    for row in scores:
        for group in ("all", strata[row["realization"]]):
            groups[group, row["regime"]].append(row)
    for (group, regime), rows in groups.items():
        stats = results["regimes"][group][regime]
        assert len(rows) == stats["n"]
        assert sum(float(r["covered"]) for r in rows) == stats["covered"]
        for actual, expected in (
            (fmean(float(r["width"]) for r in rows), stats["width"]["estimate"]),
            (fmean(float(r["error"]) for r in rows), stats["bias"]["estimate"]),
            (fmean(float(r["crps"]) for r in rows), stats["crps"]["estimate"]),
            (math.sqrt(fmean(float(r["error"])**2 for r in rows)), stats["rmse"]["estimate"]),
        ):
            assert abs(actual - expected) < tol

    with tempfile.TemporaryDirectory() as folder:
        bad = Path(folder) / "future.csv"
        write_csv(bad, (*FEATURES, "future_burden"), (("matched", CASE_IDS[0], "holdout", 1, 2, 3, 4, .5),))
        try:
            issue(bad, Path(folder) / "bad-forecast.csv")
        except ValueError as error:
            if str(error) != "unexpected input columns":
                raise
        else:
            raise ValueError("forecast accepted a forbidden future input column")
    return {"cases_checked_per_arm": count, "reconstructed_group_metrics": len(groups),
            "maximum_absolute_errors": dict(worst), "future_column_rejected": True}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.evidence), indent=2, allow_nan=False))
