"""Score sealed T32 forecasts and independent realization pairs."""
import json
from argparse import ArgumentParser
from collections import Counter
from pathlib import Path
from statistics import NormalDist

import numpy as np

from study import ARMS, BASE, CONFIG, FORECASTS, HORIZONS, LABELS, METHODS, N
from study import digest, dump, output, rows, targets, verify_lock, verify_sources
from scores import crps as scalar_crps
from scores import wilson

TARGETS = ("burden", "rgb_t550", "lwir_t11")
HORIZON = HORIZONS.index(6)
MARGINAL_SIZE = CONFIG["marginal_size"]
MULTIPLICITY_Z = NormalDist().inv_cdf(1 - 0.05 / 6)


def row_index(row):
    ident = int(row["realization"]) - BASE
    h = HORIZONS.index(int(row["horizon_s"]))
    if not 0 <= ident < 2 * N or (row["case"], row["split"]) != ("matched", "holdout"):
        raise ValueError("row outside frozen roster")
    return ident // N, h, ident % N


def load_forecasts(path):
    sample = np.empty((2, 2, len(HORIZONS), N, MARGINAL_SIZE))
    seen = np.zeros(sample.shape[:-1], dtype=bool)
    statuses = [Counter(), Counter()]
    ess = np.empty(sample.shape[:-1])
    for row in rows(path, FORECASTS):
        arm, h, index = row_index(row)
        method = METHODS.index(row["method"])
        key = arm, method, h, index
        if seen[key]:
            raise ValueError("duplicate forecast row")
        if not row["burden_samples"] or row["status"] not in ("conditioned", "prior_fallback", "prior_only"):
            raise ValueError(f"incomplete forecast cohort at {key}: {row['status']} {row['flags']}")
        part = np.array(json.loads(row["burden_samples"]))
        if (part.shape != (MARGINAL_SIZE,) or not np.isfinite(part).all()
                or np.any((part < 0) | (part > 1)) or np.any(np.diff(part) < 0)):
            raise ValueError("invalid ordered burden draws")
        sample[key] = part
        seen[key] = True
        ess[key] = float(row["ess"])
        if h == 0 and method == 0:
            statuses[arm][f"{row['status']}:{row['flags']}"] += 1
    if not seen.all() or not np.isfinite(ess).all():
        raise ValueError("incomplete forecast support")
    return sample, statuses, ess


def load_truth(path):
    truth = np.empty((2, len(HORIZONS), N, 3))
    seen = np.zeros(truth.shape[:-1], dtype=bool)
    for row in rows(path, LABELS):
        key = row_index(row)
        value = tuple(float(row[target]) for target in TARGETS)
        if seen[key] or not all(0 <= v <= 1 for v in value) or value != targets(value[0]):
            raise ValueError("invalid, duplicate or misbound truth row")
        truth[key] = value
        seen[key] = True
    if not seen.all():
        raise ValueError("missing truth rows")
    return truth


def optical(samples, target):
    if target == "burden":
        return samples
    index = TARGETS.index(target)
    # Evaluate the frozen map once per unique quantile value, then restore array order.
    values, IDs = np.unique(samples, return_inverse=True)
    mapped = np.array([targets(float(value))[index] for value in values])
    return mapped[IDs].reshape(samples.shape)


def metrics(samples, observed, threshold=None):
    ordered = np.sort(samples, axis=-1)
    lo, hi = np.quantile(ordered, CONFIG["interval"], axis=-1)
    residual = ordered - observed[:, None]
    triangle = (2 * np.arange(MARGINAL_SIZE) + 1 - MARGINAL_SIZE) / MARGINAL_SIZE**2
    result = {
        "coverage": ((lo <= observed) & (observed <= hi)).astype(float),
        "low_miss": (observed < lo).astype(float),
        "high_miss": (observed > hi).astype(float),
        "bias": residual.mean(axis=-1),
        "sd": ordered.std(axis=-1),
        "width": hi - lo,
        "crps": abs(residual).mean(axis=-1) - ordered @ triangle,
    }
    if threshold is not None:
        prob = (ordered < threshold).mean(axis=-1)
        actual = (observed < threshold).astype(float)
        result.update({"brier": (prob - actual)**2, "event": actual, "probability": prob})
    return result


def interval(values, critical=1.96):
    mean = float(values.mean())
    delta = critical * float(values.std(ddof=1)) / np.sqrt(len(values))
    return [mean, float(mean - delta), float(mean + delta)]


def summarize(metric, mask):
    n = int(mask.sum())
    record = {"n": n}
    for column, values in metric.items():
        subset = values[mask]
        if column == "coverage":
            hits = int(subset.sum())
            record.update({"coverage": [hits / n, *wilson(hits, n)], "covered": hits})
        elif column in ("low_miss", "high_miss", "event"):
            record[column] = int(subset.sum())
        else:
            record[column] = interval(subset)
    return record


def contrasts(before, after, mask):
    return {key: interval((after[key] - before[key])[mask])
            for key in ("coverage", "bias", "sd", "width", "crps", "brier") if key in before}


def absolute_bounds(bounds, nominal=0.95):
    lo, hi = (v - nominal for v in bounds)
    return [0.0 if lo <= 0 <= hi else min(abs(lo), abs(hi)), max(abs(lo), abs(hi))]


def primary_result(ledger):
    z = NormalDist().inv_cdf(1 - 0.05 / 4)
    joint = [ledger[arm, 0, HORIZON, 0] for arm in (0, 1)]
    skill = [joint[arm]["crps"] - ledger[arm, 1, HORIZON, 0]["crps"] for arm in (0, 1)]
    effect = {key: interval(joint[1][key] - joint[0][key], MULTIPLICITY_Z) for key in ("coverage", "crps")}
    effect["crps_skill_erosion"] = interval(skill[1] - skill[0], MULTIPLICITY_Z)
    raw_bounds = []
    for cell in joint:
        p = float(cell["coverage"].mean())
        k = z**2 / N
        center = (p + k / 2) / (1 + k)
        half = z * np.sqrt(p * (1 - p) / N + k / (4 * N)) / (1 + k)
        raw_bounds.append([p, float(center - half), float(center + half)])
    distance = [absolute_bounds(row[1:]) for row in raw_bounds]
    calibration = "inconclusive"
    if distance[1][0] > distance[0][1]:
        calibration = "degraded"
    elif distance[0][0] > distance[1][1]:
        calibration = "improved"
    return {"misspecified_minus_matched_simultaneous95": effect,
            "arm_coverage_simultaneous95": raw_bounds,
            "absolute_coverage_error_bounds": distance, "calibration_distance_decision": calibration,
            "joint_minus_climatology_crps_pointwise95": [interval(values) for values in skill]}


def controls(sample, truth, ledger):
    original = sample[0, 0, HORIZON]
    observed = truth[0, HORIZON, :, 0]
    base = ledger[0, 0, HORIZON, 0]
    center = original.mean(axis=-1, keepdims=True)
    narrow = metrics(center + 0.5 * (original - center), observed)
    shifted = metrics(np.clip(original + 0.25, 0, 1), observed)
    narrow_effect = interval(narrow["coverage"] - base["coverage"])
    shift_crps = interval(shifted["crps"] - base["crps"])
    shift_bias = interval(shifted["bias"] - base["bias"])
    # Check an explicit, quadratic empirical identity independently of order statistics.
    errors = []
    for distribution, case in ((original, base), (center + 0.5*(original - center), narrow),
                               (np.clip(original + 0.25, 0, 1), shifted)):
        for i in range(8):
            values = distribution[i]
            check = np.mean(abs(values - observed[i])) - 0.5 * np.mean(abs(values[:, None] - values))
            errors.append(abs(check - case["crps"][i]))
            errors.append(abs(scalar_crps(sorted(values), observed[i]) - case["crps"][i]))
    passed = narrow_effect[2] < 0 and shift_crps[1] > 0 and shift_bias[1] > 0 and max(errors) <= 5e-14
    return {"passed": bool(passed), "crps_identity_checks": len(errors), "crps_identity_max_error": max(errors),
            "matched_original_coverage": float(base["coverage"].mean()),
            "narrowed_coverage": float(narrow["coverage"].mean()), "narrowed_minus_original_coverage": narrow_effect,
            "shifted_minus_original_crps": shift_crps, "shifted_minus_original_bias": shift_bias}


def evaluate(folder):
    verify_sources()
    verify_lock(folder)
    if digest(folder / "forecasts-replay.csv") != digest(folder / "forecasts.csv"):
        raise ValueError("issue-only replay changed")
    sample, statuses, ess = load_forecasts(folder / "forecasts.csv")
    truth = load_truth(folder / "truth.csv")
    burden_class = np.digitize(truth[:, 0, :, 0], [0.35, 0.65])
    groups = {"all": np.ones(N, dtype=bool),
              **{name: burden_class[0] == i for i, name in enumerate(("low", "middle", "high"))}}
    ledger = {}
    for arm in (0, 1):
        for method in (0, 1):
            for h in range(len(HORIZONS)):
                for target, name in enumerate(TARGETS):
                    threshold = (None, CONFIG["rgb_event_below"], CONFIG["lwir_event_below"])[target]
                    ledger[arm, method, h, target] = metrics(
                        optical(sample[arm, method, h], name), truth[arm, h, :, target], threshold)

    primary = primary_result(ledger)
    control = controls(sample, truth, ledger)
    issue_rows = list(rows(folder / "issues.csv", ("case", "realization", "split",
                                                   "R_code", "G_code", "B_code", "lwir_code")))
    same_codes = np.array([all(p[k] == q[k] for k in ("R_code", "G_code", "B_code", "lwir_code"))
                           for p, q in zip(issue_rows[:N], issue_rows[N:], strict=True)])
    if not np.array_equal(sample[0][:, :, same_codes], sample[1][:, :, same_codes]):
        raise ValueError("equal issue codes gave different forecasts")

    support = {"realization_pairs": N, "joint_issue_status_and_flags": statuses,
               "joint_ess_min_median_max": [np.percentile(a[0, 0], [0, 50, 100]).tolist() for a in ess],
               "matched_issue_truth_stratum_counts": {label: int(mask.sum()) for label, mask in groups.items()},
               "misspecified_issue_truth_bins_different": int((burden_class[0] != burden_class[1]).sum()),
               "paired_identical_issue_codes": int(same_codes.sum()), "native_forecast_rows": int(np.prod(sample.shape[:-1])),
               "truth_rows": int(np.prod(truth.shape[:-1])), "byte_identical_replay_after_truth": True}
    summary = []
    effects = []
    for stratum, mask in groups.items():
        for h, horizon in enumerate(HORIZONS):
            for target, name in enumerate(TARGETS):
                if stratum != "all" and target != 0:
                    continue
                for arm, condition in enumerate(ARMS):
                    for method, model in enumerate(METHODS):
                        row = summarize(ledger[arm, method, h, target], mask)
                        summary.append({"condition": condition, "method": model, "horizon": horizon,
                                        "target": name, "stratum": stratum, **row})
                old_joint, new_joint = [ledger[a, 0, h, target] for a in (0, 1)]
                skills = [j["crps"] - ledger[a, 1, h, target]["crps"]
                          for a, j in enumerate((old_joint, new_joint))]
                effects.append({
                    "horizon": horizon, "target": name, "stratum": stratum, "pairs": int(mask.sum()),
                    "misspecified_minus_matched_joint_95": contrasts(old_joint, new_joint, mask),
                    "joint_minus_climatology_crps_95": [interval(a[mask]) for a in skills],
                    "misspecified_minus_matched_crps_skill_erosion_95": interval((skills[1] - skills[0])[mask]),
                })
    dump(folder / "results.json", {"primary": primary, "controls": control, "support": support,
                                   "scores": summary, "paired": effects})
    if not control["passed"]:
        raise ValueError("negative-control or CRPS audit gate failed")
    with (folder / "contributions.csv").open("x", newline="") as stream:
        fields = ("condition", "method", "horizon_s", "target", "paired_index", "coverage",
                  "low_miss", "high_miss", "bias", "sd", "width", "crps", "event", "probability", "brier")
        writer = output(stream, fields)
        for (arm, method, h, target), values in ledger.items():
            for i in range(N):
                writer.writerow((ARMS[arm], METHODS[method], HORIZONS[h], TARGETS[target], i,
                                 *(float(values[k][i]) if k in values else "" for k in fields[5:])))


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    evaluate(args.folder)
