"""Independent scoring of the new renderer's sealed observations and decisions."""

import argparse
from collections import defaultdict
import csv
from itertools import product
import json
from pathlib import Path
import random
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "identity"))
from evaluate import ARMS, digest, index, metrics, outcome, quantile, rows, verdict

PLAN = json.loads((HERE / "plan.json").read_text())
AXES = ("offset", "pose", "blur", "size_px", "divisor")
LEVELS = tuple(tuple(map(str, PLAN[key])) for key in (
    "offsets_px", "roll_degrees", "chroma_optics", "footprints_px", "lwir_divisors"))


def bind(references, decisions, baseline):
    labels = index(references, lambda row: row["id"])
    observed = index(references, lambda row: (row["scene"], *(row[axis] for axis in AXES), row["control"]))
    expected = set(product((f"transfer-{i:02d}" for i in range(PLAN["scene_count"])), *LEVELS, ("target", "decoy")))
    originals = index([r for r in baseline if r["arm"] == "A01"], lambda r: r["id"])
    arm_rows = index(decisions, lambda row: (row["id"], row["arm"]))
    if set(observed) != expected or set(originals) != set(labels) or set(arm_rows) != set(product(labels, ARMS)):
        raise ValueError("incomplete or ambiguous transfer evidence roster")
    result = []
    for key, label in labels.items():
        assignment = PLAN["assignment"]
        scene = int(label["scene"].rsplit("-", 1)[1])
        if label["decoy_type"] != assignment[scene % len(assignment)]:
            raise ValueError("incorrect decoy assignment in the frozen roster")
        base = originals[key]
        original = {name: base[name] for name in ("proposal_x", "proposal_y", "support", "raw_score")}
        original.update(base_status=base["status"], base_reason=base["reason"], base_route=base["route"],
                        original_a01_p=base["probability"],
                        bin=str(min(int(float(base["raw_score"]) * 10), 9)) if base["proposal_x"] else "")
        paired = {arm: arm_rows[key, arm] for arm in ARMS}
        for arm, row in paired.items():
            if any(row[name] != value for name, value in original.items()):
                raise ValueError("diagnostic altered a frozen A01 field")
            admitted = {"C0": {"unused"}, "C1": {"match", "mismatch", "unavailable"}, "C2": {"unavailable"}}[arm]
            if row["cue_status"] not in admitted or row["status"] != (
                    "abstain" if row["cue_status"] == "mismatch" else base["status"]):
                raise ValueError("invalid cue, coverage control or decision status")
        result.append((label, paired))
    return result


def by_scene(records):
    counts = defaultdict(lambda: {arm: [0, 0, 0] for arm in ARMS})
    for label, views in records:
        for arm, view in views.items():
            tally = counts[label["scene"]][arm]
            for i, value in enumerate(outcome(label, view)):
                tally[i] += value
    return sorted(counts.items())


def intervals(clusters, denom):
    n = len(clusters)
    rng = random.Random(PLAN["bootstrap_seed"])
    draws = [rng.choices(range(n), k=n) for _ in range(PLAN["bootstrap_draws"])]
    result = {}
    for arm in ARMS[1:]:
        contrast = ([a[arm][0] - a["C0"][0] for _, a in clusters],
                    [a["C0"][1] - a[arm][1] for _, a in clusters])
        result[arm] = {}
        for metric, delta in zip(("target_rate_difference", "decoy_rate_reduction"), contrast, strict=True):
            sampled = [sum(delta[i] for i in draw) / denom for draw in draws]
            result[arm][metric] = {"point": sum(delta) / denom,
                                   "interval95": [quantile(sampled, p) for p in (.025, .975)]}
    eligible = sum(a["C0"][0] > 0 for _, a in clusters)
    losses = sum(a["C1"][0] < a["C0"][0] for _, a in clusters)
    result.update(eligible_retention_scenes=eligible, scenes_with_target_loss=losses,
                  upper95_scene_loss=1 - .05**(1 / eligible) if eligible and not losses else None)
    return result


def checks(output):
    lock = output / "transfer_lock.json"
    manifest = output / "run_manifest.json"
    data = json.loads(manifest.read_text())
    if data["lock_sha256"] != digest(lock) or json.loads(lock.read_text())["code"]["assess.py"] != digest(Path(__file__)):
        raise ValueError("assessment differs from the transfer lock")
    for name, expected in data["files"].items():
        if digest(output / name) != expected:
            raise ValueError(f"transfer artifact hash mismatch: {name}")
    original = output / "visible_frozen.csv"
    if digest(original) != digest(output / "covered_frozen.csv"):
        raise ValueError("invariant frozen decisions differ by visibility")
    return manifest, original


def assess(output):
    manifest, original = checks(output)
    records = bind(rows(output / "reference.csv"), rows(output / "paired_decisions.csv"), rows(original))
    cells = defaultdict(list)
    for label, pair in records:
        strata = ["all", *(f"{axis}/{label[axis]}" for axis in (*AXES, "decoy_type")),
                  "cell/" + "/".join(label[axis] for axis in AXES)]
        for name in strata:
            cells[name].append((label, pair))
    result = {}
    for name, cell in cells.items():
        clusters = by_scene(cell)
        summary = {arm: metrics(cell, arm) for arm in ARMS}
        result[name] = {"metrics": summary, "paired": intervals(clusters, summary["C0"]["targets"])}
    eligible_cells = [(name, entry["metrics"]["C1"]) for name, entry in result.items()
                      if name.startswith("cell/") and entry["metrics"]["C1"]["c0_correct"]]
    order = sorted(eligible_cells, key=lambda item: (item[1]["target_retention"], -item[1]["c0_correct"], item[0]))
    with (output / "scene_counts.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("scene", "arm", "correct_issued", "false_support", "issued"))
        writer.writerows((scene, arm, *a[arm]) for scene, a in by_scene(records) for arm in ARMS)
    primary = result["all"]
    report = {"verdict": verdict(primary["paired"], primary["metrics"]["C1"]), "strata": result,
              "worst_eligible_cells_in_retention_order": [name for name, _ in order[:8]],
              "manifest_sha256": digest(manifest), "scene_counts_sha256": digest(output / "scene_counts.csv")}
    (output / "metrics.json").write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    assess(parser.parse_args().output)
