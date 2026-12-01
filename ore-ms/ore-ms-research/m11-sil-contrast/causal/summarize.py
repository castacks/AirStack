"""Independent outcome calculations from trace and counterfactual records."""

import argparse
from collections import Counter, defaultdict
import csv
import hashlib
import json
import math
from pathlib import Path
from statistics import fmean


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def table(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def join_key(row):
    return row["scene"], row["divisor"], row["control"]


def unique(rows, key):
    index = {key(row): row for row in rows}
    if len(index) != len(rows):
        raise ValueError("duplicate diagnostic rows")
    return index


def xy(row, prefix="proposal"):
    return float(row[f"{prefix}_x"]), float(row[f"{prefix}_y"])


def correct(row, prefix="proposal"):
    if row["control"] == "decoy" or not row[f"{prefix}_x"]:
        return False
    return sum((a - b)**2 for a, b in zip(xy(row, prefix), xy(row, "target"), strict=True)) <= 1


def ratio(count, total):
    return count / total if total else None


def calibration(rows):
    issued = [row for row in rows if row["status"] == "issue"]
    probabilities = [float(row["probability"]) for row in issued]
    hits = sum(correct(row) for row in issued)
    n_target = sum(row["control"] == "target" for row in rows)
    false_support = sum(row["control"] == "decoy" for row in issued)
    accuracy = ratio(hits, len(issued))
    probability = fmean(probabilities) if issued else None
    return {"opportunities": len(rows), "targets": n_target, "decoys": len(rows) - n_target,
            "proposals": sum(bool(row["proposal_x"]) for row in rows),
            "correct_target_proposals": sum(correct(row) for row in rows),
            "issued": len(issued), "abstained": len(rows) - len(issued), "coverage": ratio(len(issued), len(rows)),
            "correct_issued": hits, "false_support": false_support, "accuracy": accuracy,
            "selective_error": None if accuracy is None else 1 - accuracy, "mean_p": probability,
            "p_minus_accuracy": probability - accuracy if issued else None,
            "issued_brier": fmean((p - correct(row))**2 for p, row in zip(probabilities, issued, strict=True)) if issued else None,
            "probability_missing": sum(row["probability"] == "" for row in rows),
            "bins": dict(Counter(row["bin"] for row in rows)),
            "routes": dict(Counter(row["route"] for row in rows)),
            "reasons": dict(Counter(row["reason"] for row in rows))}


def strata(rows):
    cells = defaultdict(list)
    for row in rows:
        for key in (("all",), ("depth", row["divisor"]), ("size_depth", row["size_px"], row["divisor"]),
                    ("size_depth_route", row["size_px"], row["divisor"], row["route"]),
                    ("size_depth_route_control", row["size_px"], row["divisor"], row["route"], row["control"])):
            cells["/".join(key)].append(row)
        if row["divisor"] != "1":
            cells["attenuated"].append(row)
    return {key: calibration(group) for key, group in cells.items()}


def intervention_counts(rows, counter, indexed):
    h1, h2, h3, h4 = (defaultdict(Counter) for _ in range(4))
    h1_max = {}
    paired = Counter()
    for row in rows:
        treatment = counter[row["id"]]
        size = row["size_px"]
        depth = row["divisor"]
        clear = indexed[row["scene"], "1", row["control"]]
        proposal_shift = math.dist(xy(row), xy(clear))
        h1_max[depth] = max(h1_max.get(depth, 0), proposal_shift)
        h1[depth].update(trials=1, lwir_candidate_absent=not row["lwir_x"],
                         route_changed=row["route"] != clear["route"],
                         proposal_moved=proposal_shift > 1e-12,
                         localization_changed=correct(row) != correct(clear),
                         issuance_changed=row["status"] != clear["status"])

        result = h2[depth]
        result["trials"] += 1
        if treatment["lwir_score_only_lwir_reliability"]:
            result.update(score_pair=1, lower_score=float(row["lwir_score"]) < float(clear["lwir_score"]),
                          higher_reliability=float(treatment["lwir_score_only_lwir_reliability"]) > float(clear["lwir_reliability"]),
                          lower_rgb_weight=float(treatment["lwir_score_only_rgb_weight"]) < float(clear["rgb_weight"]),
                          bin_changed=treatment["lwir_score_only_bin"] != clear["bin"],
                          issuance_changed=treatment["lwir_score_only_status"] != clear["status"])
        else:
            result["score_or_reliability_unobserved"] += 1

        combined = row | treatment
        h3[size].update(trials=1, footprint_bin_changed=treatment["footprint_bin"] != row["bin"],
                        footprint_flipped_issuance=treatment["footprint_status"] != row["status"],
                        footprint_changed_correctness=correct(combined, "footprint_proposal") != correct(row),
                        donor_score_flipped_issuance=treatment["score_only_status"] != row["status"],
                        restored_score_restored_issuance=treatment["footprint_reset_score_status"] == row["status"],
                        original_clear_of_cutoff=float(row["raw_score"]) >= float(row["cutoff"]))

        h4[row["control"]].update(trials=1, original_warned=row["warning"] == "1",
                                  marker_only_changed_issuance=treatment["warning_marker_only_status"] != row["status"],
                                  conflict_tested=bool(treatment["conflict_status"]),
                                  injected_warning=treatment["conflict_warning"] == "1",
                                  injected_issue=treatment["conflict_status"] == "issue",
                                  unresolved_conflict=treatment["conflict_reason"] == "conflict",
                                  resolved_but_bin_withheld=treatment["conflict_reason"] == "unqualified_score_bin")
        if row["control"] == "target":
            decoy = indexed[row["scene"], depth, "decoy"]
            paired.update(trials=1, same_bin=row["bin"] == decoy["bin"], same_status=row["status"] == decoy["status"],
                          same_stated_probability=row["probability"] == decoy["probability"],
                          both_issued=row["status"] == decoy["status"] == "issue",
                          both_withheld=row["status"] == decoy["status"] == "abstain")
    return {"h1_contrast": {depth: counts | {"max_proposal_shift_px": h1_max[depth]} for depth, counts in h1.items()},
            "h2_score_only": h2, "h3_footprint_and_qualification": h3, "h4_conflict": h4, "target_decoy_pairs": paired}


def summarize(output):
    manifest_path = output / "trace_manifest.json"
    manifest = json.loads(manifest_path.read_text())
    if set(manifest["outputs"]) != {"decision_trace.csv", "counterfactuals.csv"}:
        raise ValueError("trace manifest is incomplete")
    for filename, expected in manifest["outputs"].items():
        if sha256(output / filename) != expected:
            raise ValueError(f"trace digest mismatch: {filename}")
    rows = table(output / "decision_trace.csv")
    indexed = unique(rows, join_key)
    counter = unique(table(output / "counterfactuals.csv"), lambda row: row["id"])
    expected_keys = {(str(scene), str(depth), control) for scene in range(48)
                     for depth in (1, 2, 4, 8) for control in ("target", "decoy")}
    if set(indexed) != expected_keys or set(counter) != set(unique(rows, lambda row: row["id"])):
        raise ValueError("diagnostic population is incomplete")
    report = intervention_counts(rows, counter, indexed) | {"calibration": strata(rows),
        "trace_manifest_sha256": sha256(manifest_path), "scorer_sha256": sha256(Path(__file__))}
    with (output / "outcomes.csv").open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(("id", "scene", "divisor", "size_px", "control", "route", "bin", "status", "probability",
                         "proposal_correct", "correct_issued", "false_support", "target_error_px"))
        for row in rows:
            hit = correct(row)
            issued = row["status"] == "issue"
            target = row["control"] == "target"
            distance = math.dist(xy(row), xy(row, "target")) if target and row["proposal_x"] else None
            writer.writerow((*[row[key] for key in ("id", "scene", "divisor", "size_px", "control", "route", "bin",
                                                    "status", "probability")],
                             int(hit), int(hit and issued), int(issued and not target), distance))
    report["outcomes_sha256"] = sha256(output / "outcomes.csv")
    (output / "mechanism_metrics.json").write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    summarize(parser.parse_args().output)
