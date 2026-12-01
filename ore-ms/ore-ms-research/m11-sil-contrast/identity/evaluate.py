"""Independent standard-library evaluator for the locked cue experiment."""

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
from pathlib import Path
import random
from statistics import fmean

HERE = Path(__file__).resolve().parent
PLAN = json.loads((HERE / "plan.json").read_text())
ARMS = ("C0", "C1", "C2")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def index(records, key):
    result = {key(row): row for row in records}
    if len(result) != len(records):
        raise ValueError("ambiguous decision or label record")
    return result


def correct(label, decision):
    if label["control"] != "target" or decision["status"] != "issue":
        return False
    return sum((float(label[f"target_{k}"]) - float(decision[f"proposal_{k}"]))**2 for k in "xy") <= 1


def outcome(label, decision):
    issued = decision["status"] == "issue"
    return int(correct(label, decision)), int(issued and label["control"] == "decoy"), int(issued)


def rate(count, total):
    return count / total if total else None


def metrics(records, arm):
    positives = sum(label["control"] == "target" for label, _ in records)
    negatives = len(records) - positives
    scores = [outcome(label, decisions[arm]) for label, decisions in records]
    hits, false, issued = map(sum, zip(*scores))
    states = Counter(decisions[arm]["cue_status"] for _, decisions in records)
    paired = [(outcome(label, ds["C0"]), outcome(label, ds[arm])) for label, ds in records]
    base_target = sum(a[0] for a, _ in paired)
    base_decoy = sum(a[1] for a, _ in paired)
    retained = sum(a[0] and b[0] for a, b in paired)
    rejected = sum(a[1] and not b[1] for a, b in paired)
    original = [(float(decisions[arm]["original_a01_p"]), score[0]) for (_, decisions), score in zip(records, scores, strict=True)
                if score[2]]
    return {"opportunities": len(records), "targets": positives, "decoys": negatives, "issued": issued,
            "abstained": len(records) - issued, "coverage": rate(issued, len(records)), "correct_issued": hits,
            "correct_rate": rate(hits, positives), "false_support": false, "false_support_rate": rate(false, negatives),
            "selective_error": rate(issued - hits, issued), "c0_correct": base_target, "retained_correct": retained,
            "target_retention": rate(retained, base_target), "c0_false_support": base_decoy, "rejected_c0_decoys": rejected,
            "decoy_rejection": rate(rejected, base_decoy), "cue_status_counts": dict(states),
            "cue_availability": rate(states["match"] + states["mismatch"], len(records)) if arm != "C0" else None,
            "cue_target_mismatches": sum(label["control"] == "target" and ds[arm]["cue_status"] == "mismatch"
                                         for label, ds in records),
            "cue_decoy_matches": sum(label["control"] == "decoy" and ds[arm]["cue_status"] == "match"
                                     for label, ds in records),
            "original_probability_n": len(original), "original_probability_mean": fmean(p for p, _ in original) if original else None,
            "original_probability_brier": fmean((p - y)**2 for p, y in original) if original else None}


def bind(reference, decisions, frozen):
    labels = index(reference, lambda row: row["id"])
    decision = index(decisions, lambda row: (row["id"], row["arm"]))
    original = index([row for row in frozen if row["arm"] == "A01"], lambda row: row["id"])
    scenes = PLAN["holdout"]["scenes"]
    required = {(f"holdout-{s:02d}", str(size), str(depth), state) for s in range(scenes)
                for size in PLAN["footprints_px"] for depth in PLAN["lwir_divisors"] for state in ("target", "decoy")}
    keys = index(reference, lambda row: (row["scene"], row["size_px"], row["divisor"], row["control"]))
    if set(keys) != required or set(original) != set(labels) or set(decision) != {(k, arm) for k in labels for arm in ARMS}:
        raise ValueError("missing, unexpected or unpaired planned rows")
    result = []
    for key, label in labels.items():
        arms = {arm: decision[key, arm] for arm in ARMS}
        base = original[key]
        for arm, row in arms.items():
            immutable = ("proposal_x", "proposal_y", "support", "raw_score")
            original_values = {k: base[k] for k in immutable} | {"base_status": base["status"],
                              "base_reason": base["reason"], "base_route": base["route"], "original_a01_p": base["probability"]}
            expected_bin = str(min(int(float(base["raw_score"]) * 10), 9)) if base["proposal_x"] else ""
            if any(row[k] != v for k, v in original_values.items()) or row["bin"] != expected_bin:
                raise ValueError("diagnostic altered a frozen decision field")
            allowed = {"C0": ("unused",), "C1": ("match", "mismatch", "unavailable"), "C2": ("unavailable",)}[arm]
            if row["cue_status"] not in allowed or row["status"] != (
                    "abstain" if row["cue_status"] == "mismatch" else base["status"]):
                raise ValueError("invalid decision filter or occlusion behavior")
        result.append((label, arms))
    return result


def quantile(values, p):
    ordered = sorted(values)
    j = p * (len(ordered) - 1)
    i = int(j)
    return ordered[i] + (j - i) * (ordered[i + 1] - ordered[i])


def paired(records):
    per_scene = defaultdict(lambda: {arm: [0, 0, 0] for arm in ARMS})
    for label, decisions in records:
        for arm in ARMS:
            current = per_scene[label["scene"]][arm]
            per_scene[label["scene"]][arm] = [a + b for a, b in zip(current, outcome(label, decisions[arm]), strict=True)]
    scenes = sorted(per_scene)
    n = len(scenes)
    denom = len(records) // 2
    rng = random.Random(PLAN["bootstrap"]["seed"])
    picks = [rng.choices(range(n), k=n) for _ in range(PLAN["bootstrap"]["draws"])]
    result = {}
    for arm in ARMS[1:]:
        delta = [(per_scene[s][arm][0] - per_scene[s]["C0"][0], per_scene[s]["C0"][1] - per_scene[s][arm][1]) for s in scenes]
        for column, name in enumerate(("target_rate_difference", "decoy_rate_reduction")):
            sampled = [sum(delta[i][column] for i in pick) / denom for pick in picks]
            result.setdefault(arm, {})[name] = {"point": sum(d[column] for d in delta) / denom,
                                               "interval95": [quantile(sampled, p) for p in (.025, .975)]}
    eligible = sum(per_scene[s]["C0"][0] > 0 for s in scenes)
    losses = sum(per_scene[s]["C1"][0] < per_scene[s]["C0"][0] for s in scenes)
    result["eligible_retention_scenes"] = eligible
    result["scenes_with_target_loss"] = losses
    result["upper95_scene_loss"] = 1 - .05 ** (1 / eligible) if eligible and not losses else None
    return result, per_scene


def verdict(uncertainty, visible):
    rejection = uncertainty["C1"]["decoy_rate_reduction"]
    bound = uncertainty["upper95_scene_loss"]
    if visible["c0_correct"] == 0:
        return "INCONCLUSIVE"
    if visible["c0_correct"] - visible["retained_correct"] > PLAN["maximum_observed_target_losses"] or rejection["point"] <= 0:
        return "CONTRADICTED"
    if bound is not None and bound <= PLAN["maximum_one_sided_95_scene_loss_bound"] and (
            rejection["interval95"][0] > PLAN["primary_minimum_decoy_reduction_interval_lower"]):
        return "SUPPORTED"
    return "INCONCLUSIVE"


def evaluate(output):
    manifest = json.loads((output / "run_manifest.json").read_text())
    lock = json.loads((output / "rule_lock.json").read_text())
    if manifest["split"] != "holdout" or manifest["provenance"] != lock["provenance"] or (
            lock["provenance"]["code"]["evaluate.py"] != digest(Path(__file__)) or
            lock["provenance"]["code"]["plan.json"] != digest(HERE / "plan.json")):
        raise ValueError("held-out evaluation has no matching lock")
    for name, expected in manifest["files"].items():
        if digest(output / name) != expected:
            raise ValueError(f"held-out artifact hash mismatch: {name}")
    if (output / "visible_frozen.csv").read_bytes() != (output / "occluded_frozen.csv").read_bytes():
        raise ValueError("frozen baseline differs by visibility condition")
    records = bind(rows(output / "reference.csv"), rows(output / "paired_decisions.csv"), rows(output / "visible_frozen.csv"))
    cells = defaultdict(list)
    for label, decisions in records:
        cells["all"].append((label, decisions))
        cells[f"size/{label['size_px']}"].append((label, decisions))
        cells[f"size_depth/{label['size_px']}/{label['divisor']}"].append((label, decisions))
        if label["control"] == "decoy":
            key = "copied" if label["copied_decoy"] == "1" else "wrong_pattern"
            cells[f"decoy/{key}"].append((label, decisions))
    report = {name: {arm: metrics(cell, arm) for arm in ARMS} for name, cell in cells.items()}
    stats, scenes = paired(records)
    with (output / "scene_counts.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("scene", "arm", "correct_issued", "false_support", "issued"))
        writer.writerows((s, arm, *scenes[s][arm]) for s in sorted(scenes) for arm in ARMS)
    summary = {"verdict": verdict(stats, report["all"]["C1"]), "metrics": report, "paired": stats,
               "manifest_sha256": digest(output / "run_manifest.json"), "rule_lock_sha256": digest(output / "rule_lock.json"),
               "scene_counts_sha256": digest(output / "scene_counts.csv")}
    (output / "metrics.json").write_text(json.dumps(summary, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    evaluate(parser.parse_args().output)
