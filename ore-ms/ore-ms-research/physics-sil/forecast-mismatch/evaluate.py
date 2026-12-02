"""Score locked T06 forecasts without importing the M08 predictor or scorer."""
import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
from statistics import NormalDist

import numpy as np

from study import CASE_IDS, CONFIG, FORECASTS, LABELS, PLAN, dump, verify_lock, write_csv

NORM = NormalDist()
Z = NORM.inv_cdf(1 - PLAN["alpha"] / 2)
Z_COV = NORM.inv_cdf(1 - PLAN["alpha"] / (2 * len(PLAN["tau_s"]) * 4))


def load_rows(path, fields):
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        if tuple(reader.fieldnames or ()) != fields:
            raise ValueError(f"wrong schema in {path.name}")
        rows = list(reader)
    if any(set(row) != set(fields) or None in row.values() for row in rows):
        raise ValueError(f"invalid row in {path.name}")
    return rows


def roster(rows):
    expected = {str(i) for i in CASE_IDS}
    mapped = {row["realization"]: row for row in rows}
    if len(rows) != len(expected) or set(mapped) != expected:
        raise ValueError("missing, duplicate or unexpected realization")
    return [mapped[str(i)] for i in CASE_IDS]


def bands(samples):
    probabilities = PLAN["quantiles"]
    return np.quantile(samples, probabilities, axis=1, method="linear")


def wilson(successes, n, critical):
    p = successes / n
    z2 = critical**2
    mid = (p + z2 / (2 * n)) / (1 + z2 / n)
    half = critical * math.sqrt(p * (1 - p) / n + z2 / (4 * n**2)) / (1 + z2 / n)
    return [max(0, mid - half), min(1, mid + half)]


def coverage_class(bounds):
    target, margin = PLAN["coverage_target"], PLAN["coverage_tolerance"]
    if bounds[0] > target + margin:
        return "OVERCOVERAGE"
    if bounds[1] < target - margin:
        return "UNDERCOVERAGE"
    if target - margin <= bounds[0] and bounds[1] <= target + margin:
        return "CALIBRATED"
    return "INCONCLUSIVE"


def normal_interval(values, *, root_mean=False):
    mean = float(np.mean(values))
    radius = Z * float(np.std(values, ddof=1)) / math.sqrt(len(values))
    limits = [mean - radius, mean + radius]
    if root_mean:
        return {"estimate": math.sqrt(mean), "interval": [math.sqrt(max(0, value)) for value in limits]}
    return {"estimate": mean, "interval": limits}


def crps(samples, truth):
    """Order-statistic identity for the empirical distribution's pair separation."""
    ordered = np.sort(samples, axis=1)
    n = ordered.shape[1]
    coefficients = 2 * np.arange(n) + 1 - n
    return np.mean(abs(ordered - truth[:, None]), axis=1) - (ordered @ coefficients) / n**2


def per_case(samples, truth, low, high):
    return {"covered": ((low <= truth) & (truth <= high)).astype(float),
            "low_miss": truth < low, "high_miss": truth > high, "width": high - low,
            "error": samples.mean(axis=1) - truth,
            "crps": crps(samples, truth)}


def summarize(values):
    n = len(values["error"])
    if n < 2:
        return {"n": n, "calibration": "INCONCLUSIVE"}
    hits = int(np.sum(values["covered"]))
    limits = wilson(hits, n, Z_COV)
    target = PLAN["coverage_target"]
    delta = [endpoint - target for endpoint in limits]
    absolute_limits = [0 if delta[0] <= 0 <= delta[1] else min(map(abs, delta)), max(map(abs, delta))]
    return {"n": n, "covered": hits, "coverage": hits / n, "coverage_interval": limits,
            "calibration_error": hits / n - target, "calibration_error_interval": delta,
            "absolute_calibration_error": abs(hits / n - target), "absolute_calibration_error_interval": absolute_limits,
            "calibration": coverage_class(limits) if n >= PLAN["min_stratum_cases"] else "INCONCLUSIVE",
            "low_misses": int(sum(values["low_miss"])), "high_misses": int(sum(values["high_miss"])),
            "width": normal_interval(values["width"]), "bias": normal_interval(values["error"]),
            "rmse": normal_interval(values["error"]**2, root_mean=True), "crps": normal_interval(values["crps"])}


def effect(after, before):
    metrics = {label: normal_interval(after[key] - before[key])
               for label, key in (("coverage", "covered"), ("width", "width"), ("bias", "error"), ("crps", "crps"))}
    a, b = after["error"]**2, before["error"]**2
    rmse_a, rmse_b = math.sqrt(float(a.mean())), math.sqrt(float(b.mean()))
    delta = rmse_a - rmse_b
    influence = (a - a.mean()) / (2 * rmse_a) - (b - b.mean()) / (2 * rmse_b)
    radius = Z * float(np.std(influence, ddof=1)) / math.sqrt(len(influence))
    return metrics | {"rmse": {"estimate": delta, "interval": [delta - radius, delta + radius]}}


def evaluate(root):
    verify_lock(root)
    forecasts = roster(load_rows(root / "forecasts.csv", FORECASTS))
    labels = roster(load_rows(root / "labels.csv", LABELS))
    if any((r["case"], r["split"], r["method"], r["horizon_s"]) !=
           (PLAN["feature_case"], PLAN["split"], PLAN["method"], str(PLAN["horizon_s"])) for r in forecasts):
        raise ValueError("wrong forecast metadata")
    status = Counter(row["status"] for row in forecasts)
    flags = Counter(row["flags"] for row in forecasts)
    if any(r["status"] not in ("conditioned", "prior_fallback") or not r["burden_samples"] for r in forecasts):
        raise ValueError("incomplete forecast cohort or unexpected abstention")
    samples = np.array([json.loads(row["burden_samples"]) for row in forecasts], dtype=float)
    if samples.shape != (len(CASE_IDS), CONFIG["marginal_size"]) or not np.isfinite(samples).all():
        raise ValueError("invalid draw count or nonfinite draws")
    if np.any((samples < 0) | (samples > 1)):
        raise ValueError("draws outside burden domain")
    values = np.array([[float(row[k]) for k in LABELS[1:]] for row in labels])
    if not np.isfinite(values).all() or np.any((values < 0) | (values > 1)):
        raise ValueError("invalid label values")
    low, high = bands(samples)
    profiles = {name: per_case(samples, label, low, high)
                for name, label in zip(PLAN["tau_s"], values[:, 1:].T, strict=True)}
    cut1, cut2 = PLAN["stratum_edges"]
    issue = values[:, 0]
    masks = {"all": np.ones(len(issue), dtype=bool), "low": issue < cut1,
             "middle": (issue >= cut1) & (issue < cut2), "high": issue >= cut2}
    groups = {group: {name: {k: vals[mask] for k, vals in profile.items()} for name, profile in profiles.items()}
              for group, mask in masks.items()}
    reports = {group: {name: summarize(profile) for name, profile in cases.items()} for group, cases in groups.items()}
    effects = {group: {f"{a}-{b}": effect(cases[a], cases[b]) for a, b in (("C1", "C0"), ("C2", "C0"), ("C2", "C1"))}
               for group, cases in groups.items() if masks[group].sum() >= PLAN["min_stratum_cases"]}
    changes = {group: {name: outcomes[name]["calibration"] for name in ("C1", "C2")
                       if outcomes["C0"]["calibration"] == "CALIBRATED" and
                       outcomes[name]["calibration"] in ("OVERCOVERAGE", "UNDERCOVERAGE")}
               for group, outcomes in reports.items()}
    center = (low + high) / 2
    half = PLAN["narrow_width_factor"] * (high - low) / 2
    narrow = summarize(per_case(samples, values[:, 1], center - half, center + half))
    guard = load_rows(root / "guard.csv", FORECASTS)
    guard_ok = (len(guard) == PLAN["declared_guard_cases"] and
                [int(r["realization"]) for r in guard] == list(CASE_IDS[:len(guard)]) and
                all(r["status"] == "abstain" and r["flags"] == "dynamics_unconstrained"
                    and not r["burden_samples"] for r in guard))
    if narrow["calibration"] != "UNDERCOVERAGE" or not guard_ok:
        raise ValueError("required negative control did not behave as specified")
    if (root / "forecasts.csv").read_bytes() != (root / "replay.csv").read_bytes():
        raise ValueError("forecast replay changed after labels existed")
    dump(root / "results.json", {"regimes": reports, "paired_effects": effects, "mismatch_calibration_failures": changes,
                                 "counts": dict(status), "flags": dict(flags), "narrow_control": narrow,
                                 "declared_unsupported_guard_pass": guard_ok, "byte_identical_replay": True})
    write_csv(root / "case-scores.csv", ("regime", "realization", *profiles["C0"]), (
        (name, ident, *(float(metric[i]) for metric in profile.values()))
        for name, profile in profiles.items() for i, ident in enumerate(CASE_IDS)
    ))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    evaluate(parser.parse_args().evidence)
