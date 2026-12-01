"""Recompute scientific metrics from sealed rows using only the standard library."""

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
import random
from statistics import fmean


HERE = Path(__file__).resolve().parent
PLAN = json.loads((HERE / "plan.json").read_text())


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def table(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def unique(rows, key):
    result = {}
    for row in rows:
        identity = key(row)
        if identity in result:
            raise ValueError(f"duplicate record {identity}")
        result[identity] = row
    return result


def score(label, decision):
    present = label["control"] == "target"
    proposal = decision["proposal_x"] != "" and decision["proposal_y"] != ""
    issued = decision["status"] == "issue"
    if (decision["status"] not in ("issue", "abstain") or issued and not proposal
            or bool(decision["proposal_x"]) != bool(decision["proposal_y"])
            or present != bool(label["target_x"] and label["target_y"])):
        raise ValueError("invalid proposal, decision or reference")
    probability = float(decision["probability"]) if decision["probability"] != "" else None
    if probability is not None and (not proposal or not 0 <= probability <= 1):
        raise ValueError("invalid candidate probability")
    if issued and probability is None:
        raise ValueError("issued proposal lacks a qualified probability")
    coordinates = tuple(float(decision[k]) for k in ("proposal_x", "proposal_y")) if proposal else ()
    if proposal and not all(0 <= value < limit for value, limit in zip(coordinates, reversed(PLAN["geometry_px"]))):
        raise ValueError("proposal lies outside the declared finite raster")
    distance = math.dist(coordinates, (float(label["target_x"]), float(label["target_y"]))) if proposal and present else None
    correct = distance is not None and distance <= PLAN["localization_radius_px"]
    return {"present": present, "issued": issued, "correct": correct, "distance": distance,
            "probability": probability, "reason": decision["reason"], "route": decision["route"]}


def ratio(n, d):
    return n / d if d else None


def summary(scores, matched):
    n = len(scores)
    positive = sum(s["present"] for s in scores)
    issued = sum(s["issued"] for s in scores)
    supported = sum(s["issued"] and s["correct"] for s in scores)
    false_support = sum(s["issued"] and not s["present"] for s in scores)
    distance = [s["distance"] for s in scores if s["issued"] and s["distance"] is not None]
    high = [s for s in scores if s["issued"] and s["probability"] >= PLAN["high_confidence_diagnostic"]]
    probability = [s for s in scores if s["probability"] is not None]

    def brier(rows):
        return fmean((s["probability"] - s["correct"])**2 for s in rows) if rows else None

    bins = defaultdict(list)
    for row in probability:
        bins[min(int(row["probability"] * 10), 9)].append(row)
    return {"opportunities": n, "positive": positive, "negative": n - positive,
            "issued": issued, "abstained": n - issued, "supported": supported,
            "false_support": false_support, "selective_risk": ratio(issued - supported, issued),
            "issued_positive_mean_error_px": fmean(distance) if distance else None,
            "candidate_probability_n": len(probability), "candidate_brier": brier(probability),
            "matched_probability_n": len(matched), "matched_brier": brier(matched),
            "high_confidence_issued": len(high), "high_confidence_wrong": sum(not s["correct"] for s in high),
            "reliability_bins": {k: {"n": len(v), "mean_probability": fmean(s["probability"] for s in v),
                                       "accuracy": fmean(s["correct"] for s in v)} for k, v in bins.items()},
            "reasons": dict(Counter(s["reason"] for s in scores)),
            "routes": dict(Counter(s["route"] for s in scores))}


def percentile(values, probability):
    index = (len(values) - 1) * probability
    base = int(index)
    return values[base] + (values[min(base + 1, len(values) - 1)] - values[base]) * (index - base)


def paired_counts(vectors, draws):
    """Each vector is one whole scene's signed supported and false-support counts."""
    denominator = sum(total for _, _, total in vectors)
    point = [sum(row[i] for row in vectors) / denominator for i in (0, 1)]
    distributions = [[], []]
    for draw in draws:
        selected = [vectors[i] for i in draw]
        total = sum(n for _, _, n in selected)
        for i in (0, 1):
            distributions[i].append(sum(row[i] for row in selected) / total)
    for values in distributions:
        values.sort()
    intervals = [[percentile(values, p) for p in (.025, .975)] for values in distributions]
    return dict(zip(("supported_rate_difference", "false_support_rate_difference"),
                    ({"point": value, "interval95": bounds} for value, bounds in zip(point, intervals, strict=True)),
                    strict=True))


def collect(labels, decisions):
    ref = unique(labels, lambda row: row["id"])
    arms = PLAN["arms"]
    subject = unique(decisions, lambda row: (row["id"], row["arm"]))
    strata = {(scene, divisor, control) for scene in range(PLAN["scenes"])
              for divisor in PLAN["lwir_transmission_divisors"] for control in PLAN["controls"]}
    observed = unique(labels, lambda row: (int(row["scene"]), int(row["divisor"]), row["control"]))
    if (set(observed) != strata or set(subject) != {(key, arm) for key in ref for arm in arms}):
        raise ValueError("incomplete declared population or arm pairing")
    scores = {identity: score(ref[identity[0]], row) for identity, row in subject.items()}
    return observed, scores


def metrics(labels, decisions):
    observed, scores = collect(labels, decisions)
    arms = PLAN["arms"]
    divisors = PLAN["lwir_transmission_divisors"]
    primary_levels = PLAN["primary_paired_conditions"]
    novel, primary_reference = PLAN["primary_comparison"]
    totals = {}
    for name, levels in [(str(d), [d]) for d in divisors] + [("attenuated", primary_levels), ("all", divisors)]:
        keys = [row["id"] for (_, divisor, _), row in observed.items() if divisor in levels]
        matched = [key for key in keys if all(scores[key, arm]["probability"] is not None for arm in arms)]
        totals[name] = {arm: summary([scores[key, arm] for key in keys], [scores[key, arm] for key in matched])
                        for arm in arms}

    rng = random.Random(PLAN["bootstrap_seed"])
    n = PLAN["scenes"]
    draws = [rng.choices(range(n), k=n) for _ in range(PLAN["bootstrap_draws"])]
    count_rows = []
    counts = {}
    for scene in range(n):
        for divisor in divisors:
            positive, negative = [observed[scene, divisor, control]["id"] for control in PLAN["controls"]]
            for arm in arms:
                p, q = scores[positive, arm], scores[negative, arm]
                supported = int(p["issued"] and p["correct"])
                false_support = int(q["issued"])
                counts[scene, divisor, arm] = (supported, false_support)
                count_rows.append((scene, divisor, arm, 1, 1, int(p["issued"]), supported, false_support))

    def paired(levels, comparator):
        vectors = []
        for scene in range(n):
            differences = [sum(counts[scene, divisor, novel][i] - counts[scene, divisor, comparator][i]
                               for divisor in levels) for i in (0, 1)]
            vectors.append((*differences, len(levels)))
        return paired_counts(vectors, draws)

    primary = paired(primary_levels, primary_reference)
    contrasts = {arm: paired(primary_levels, arm) for arm in arms if arm != novel}
    by_depth = {str(divisor): paired([divisor], primary_reference) for divisor in divisors}
    return ({"population": {"frames": len(labels), "scenes": n, "decision_rows": len(decisions)},
             "primary": primary, "attenuated_contrasts": contrasts, "depth_contrasts_A01_minus_B03": by_depth,
             "metrics": totals}, count_rows)


def verified_manifest(output):
    manifest = json.loads((output / "manifest.json").read_text())
    expected = {"reference.csv", "fusion_decisions.csv", "observations/frames.csv", "observations/codes.npy",
                "observations/masks.npy", "observations/candidates.csv", "observations/all_baselines.csv"}
    if set(manifest["artifacts"]) != expected:
        raise ValueError("manifest misses required artifacts")
    if manifest["plan_sha256"] != sha256(HERE / "plan.json") or manifest["harness_sha256"] != sha256(HERE / "run.py"):
        raise ValueError("plan or harness hash mismatch")
    for name, expected_hash in manifest["artifacts"].items():
        if sha256(output / name) != expected_hash:
            raise ValueError(f"artifact hash mismatch: {name}")
    for name, expected_hash in manifest["frozen_inputs"].items():
        if sha256(HERE.parent / "m10" / name) != expected_hash:
            raise ValueError(f"frozen policy hash mismatch: {name}")
    return manifest


def audit(output):
    manifest = verified_manifest(output)
    result, counts = metrics(table(output / "reference.csv"), table(output / "fusion_decisions.csv"))
    with (output / "scene_counts.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("scene", "divisor", "arm", "target_opportunities", "decoy_opportunities",
                         "target_issued", "supported", "false_support"))
        writer.writerows(counts)
    result["provenance"] = {"audit_sha256": sha256(Path(__file__)), "input_and_decision_manifest": manifest,
                            "scene_counts_sha256": sha256(output / "scene_counts.csv")}
    (output / "metrics.json").write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    audit(parser.parse_args().output)
