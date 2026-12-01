"""Independent standard-library metrics and paired-scene inference for T05."""

import argparse
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import random
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "render-transfer"))
from assess import AXES, bind, digest, index, metrics, outcome, quantile, rows
from evaluate import PLAN as LOCKED, verdict as previous_verdict

PLAN = json.loads((HERE / "plan.json").read_text())
ARMS = ("C0", "C1", "C2", "C3")
COMPARISONS = (("C1", "C0"), ("C2", "C0"), ("C3", "C0"), ("C2", "C1"))


def complete(reference, decisions, baseline, trace):
    inherited = [row | {"arm": "C2"} if row["arm"] == "C3" else row for row in decisions if row["arm"] != "C2"]
    frozen = bind(reference, inherited, baseline)
    fractional = index([row for row in decisions if row["arm"] == "C2"], lambda row: row["id"])
    trace_index = index(trace, lambda row: (row["id"], row["arm"]))
    if set(fractional) != {label["id"] for label, _ in frozen} or set(trace_index) != {
            (label["id"], arm) for label, _ in frozen for arm in ARMS[1:]}:
        raise ValueError("fractional comparison or sample trace is incomplete")
    records = []
    mutable = {"arm", "status", "cue_status", "cue_reason", "strength_codes", "agreement"}
    for label, paired in frozen:
        new = fractional[label["id"]]
        covered = paired["C2"] | {"arm": "C3"}
        if any(new[k] != value for k, value in paired["C0"].items() if k not in mutable):
            raise ValueError("fractional crop changed a frozen field")
        if new["cue_status"] not in ("match", "mismatch", "unavailable") or new["status"] != (
                "abstain" if new["cue_status"] == "mismatch" else paired["C0"]["status"]):
            raise ValueError("fractional decision changed the locked filter")
        paired = paired | {"C2": new, "C3": covered}
        for arm in ARMS[1:]:
            witness = trace_index[label["id"], arm]
            if any(witness[k] != paired[arm][k] for k in mutable):
                raise ValueError("sample trace and decision disagree")
        records.append((label, paired))
    return records


def cluster_counts(records):
    counts = defaultdict(lambda: {arm: [0, 0, 0] for arm in ARMS})
    transitions = Counter()
    for label, arms in records:
        played = {arm: outcome(label, row) for arm, row in arms.items()}
        for arm, values in played.items():
            counts[label["scene"]][arm] = [a + b for a, b in zip(counts[label["scene"]][arm], values, strict=True)]
        if played["C0"][0]:
            transitions["c0_correct_to_" + ("retained" if played["C2"][0] else "lost")] += 1
            if played["C1"][0] != played["C2"][0]:
                transitions["target_rescued" if played["C2"][0] else "target_regressed"] += 1
        if played["C0"][1] and played["C1"][1] != played["C2"][1]:
            transitions["decoy_added" if played["C2"][1] else "decoy_removed"] += 1
    return sorted(counts.items()), dict(transitions)


def inference(clusters, denom):
    n = len(clusters)
    rng = random.Random(PLAN["bootstrap_seed"])
    draws = [rng.choices(range(n), k=n) for _ in range(PLAN["bootstrap_draws"])]
    result = {}
    for arm, base in COMPARISONS:
        deltas = ([counts[arm][0] - counts[base][0] for _, counts in clusters],
                  [counts[base][1] - counts[arm][1] for _, counts in clusters])
        result[f"{arm}-{base}"] = {}
        for name, series in zip(("target_rate_difference", "decoy_rate_reduction"), deltas, strict=True):
            samples = [sum(series[i] for i in draw) / denom for draw in draws]
            result[f"{arm}-{base}"][name] = {"point": sum(series) / denom,
                                            "interval95": [quantile(samples, p) for p in (.025, .975)]}
    eligible = [values for _, values in clusters if values["C0"][0]]
    losses = sum(a["C2"][0] < a["C0"][0] for a in eligible)
    return {"comparisons": result, "eligible_retention_scenes": len(eligible), "scenes_with_target_loss": losses,
            "upper95_scene_loss": 1 - .05**(1 / len(eligible)) if eligible and not losses else None}


def verdict(full, high):
    contrast = high["paired"]["comparisons"]["C2-C1"]["target_rate_difference"]
    retain = high["metrics"]["C2"]
    bound = high["paired"]["upper95_scene_loss"]
    old_input = {"C1": full["paired"]["comparisons"]["C2-C0"], "upper95_scene_loss": full["paired"]["upper95_scene_loss"]}
    legacy = previous_verdict(old_input, full["metrics"]["C2"])
    if not retain["c0_correct"]:
        return "INCONCLUSIVE"
    if legacy == "CONTRADICTED" or contrast["point"] <= 0 or (
            retain["c0_correct"] - retain["retained_correct"] > LOCKED["maximum_observed_target_losses"]):
        return "CONTRADICTED"
    if (legacy == "SUPPORTED" and contrast["interval95"][0] > 0 and bound is not None
            and bound <= LOCKED["maximum_one_sided_95_scene_loss_bound"]):
        return "SUPPORTED"
    return "INCONCLUSIVE"


def assess(output):
    manifest = output / "run_manifest.json"
    contents = json.loads(manifest.read_text())
    lock = output / "t05_lock.json"
    if contents["lock_sha256"] != digest(lock) or json.loads(lock.read_text())["code"]["assess_t05.py"] != digest(Path(__file__)):
        raise ValueError("assessment differs from the T05 lock")
    for name, expected in contents["files"].items():
        if digest(output / name) != expected:
            raise ValueError(f"T05 artifact hash mismatch: {name}")
    baseline = output / "visible_frozen.csv"
    if digest(baseline) != digest(output / "covered_frozen.csv"):
        raise ValueError("visible and covered frozen evidence differ")
    observed = complete(rows(output / "reference.csv"), rows(output / "paired_decisions.csv"), rows(baseline),
                        rows(output / "sampling_trace.csv"))
    cells = defaultdict(list)
    for label, paired in observed:
        stressed = all(label[k] == v for k, v in PLAN["high_loss"].items())
        names = ["all", "high_loss" if stressed else "lower_stress",
                 *(f"{axis}/{label[axis]}" for axis in (*AXES, "decoy_type")),
                 "cell/" + "/".join(label[axis] for axis in AXES)]
        if stressed:
            names.append(f"high_loss/size/{label['size_px']}")
        for name in names:
            cells[name].append((label, paired))
    report = {}
    for name, cell in cells.items():
        clusters, transitions = cluster_counts(cell)
        summary = {arm: metrics(cell, arm) for arm in ARMS}
        report[name] = {"metrics": summary, "paired": inference(clusters, summary["C0"]["targets"]), "transitions": transitions}
    with (output / "scene_counts.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("regime", "scene", "arm", "correct_issued", "false_support", "issued"))
        for name in ("all", "high_loss", "lower_stress"):
            clusters, _ = cluster_counts(cells[name])
            writer.writerows((name, s, arm, *values[arm]) for s, values in clusters for arm in ARMS)
    summary = {"verdict": verdict(report["all"], report["high_loss"]), "strata": report,
               "manifest_sha256": digest(manifest), "scene_counts_sha256": digest(output / "scene_counts.csv")}
    (output / "metrics.json").write_text(json.dumps(summary, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    assess(parser.parse_args().output)
