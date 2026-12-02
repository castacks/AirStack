"""Independently audit existing PF1 inputs, A01 decisions and task reliability."""
import argparse
from collections import Counter, defaultdict
import csv
from fractions import Fraction
import json
import math
from pathlib import Path
from statistics import NormalDist

import numpy as np

HERE = Path(__file__).resolve().parent
M10 = HERE.parents[1] / "m10/experiment"
PLAN = json.loads((HERE / "plan.json").read_text())
P = json.loads((M10 / "protocol.json").read_text())
STATE = json.loads((M10 / "evidence/deployment.json").read_text())


def table(path, keys):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    index = {tuple(row[key] for key in keys): row for row in rows}
    if len(index) != len(rows):
        raise ValueError(f"duplicate record in {path}")
    return index


def stripped(row):
    return {key: value for key, value in row.items() if key != "id"}


def same_frame(left, right, frames, codes, masks):
    return (stripped(frames[left,]) == stripped(frames[right,])
            and np.array_equal(codes[int(left)], codes[int(right)])
            and np.array_equal(masks[int(left)], masks[int(right)]))


def correct(found, label):
    if not found["x"] or label["feasible"] != "1":
        return False
    error = sum((Fraction(found[k]) - Fraction(label[k])) ** 2 for k in ("x", "y"))
    return error <= 1


def candidates(rows, mask):
    outputs = []
    total = P["width"] * P["height"]
    for channel, row in enumerate(rows):
        if not row["x"]:
            outputs.append(None)
            continue
        if channel == 0:
            valid = ((mask[:, :, :3] == 1).all(axis=2)).sum()
            rail = ((mask[:, :, :3] == 2).any(axis=2)).sum()
        else:
            valid = (mask[:, :, 3] == 1).sum()
            rail = (mask[:, :, 3] == 2).sum()
        x = [float(row["score"]), math.log1p(int(row["support"])) / math.log1p(total),
             int(valid) / total, int(rail) / total]
        coeff = STATE["model"]["models"][channel]["coefficients"]
        logit = coeff[0] + math.fsum(c * (2 * v - 1) for c, v in zip(coeff[1:], x, strict=True))
        outputs.append(1 / (1 + math.exp(-max(-30, min(30, logit)))))
    return outputs


def reproduce_proposal(probs, pair, proposal, decision):
    a, b = probs
    if a is None and b is None:
        score, weight, reason = 0, None, "no_candidate"
    elif a is None or b is None:
        score, weight, reason = (b, 0, "fallback_lwir") if a is None else (a, 1, "fallback_rgb")
    else:
        separation = math.hypot(*(float(pair[0][key]) - float(pair[1][key]) for key in ("x", "y")))
        if separation > P["association_px"]:
            strongest, weakest = max(a, b), min(a, b)
            if strongest >= P["conflict_min_probability"] and strongest - weakest >= P["conflict_min_margin"]:
                score, weight, reason = (a, 1, "conflict_rgb") if a >= b else (b, 0, "conflict_lwir")
            else:
                score, weight, reason = 0, None, "conflict"
        else:
            lo = P["minimum_weight"]
            weight = min(1 - lo, max(lo, a / (a + b)))
            u, v = 1 - a, 1 - b
            residual = STATE["model"]["dependence"]["associated"]["shrunken_joint_failure_residual"]
            score, reason = 1 - min(u, v, max(0, u + v - 1, u * v + residual)), "adaptive"
    observed_weight = float(proposal["rgb_weight"]) if proposal["rgb_weight"] else None
    if proposal["reason"] != reason or (weight is None) != (observed_weight is None):
        raise ValueError("independent routing disagrees with A01")
    score_error = abs(float(proposal["score"]) - score)
    weight_error = 0 if weight is None else abs(weight - observed_weight)
    rule = STATE["qualification"]["A01"]
    native_score = float(proposal["score"])
    p = rule["mapping"][min(int(native_score * P["bins"]), P["bins"] - 1)] if proposal["x"] else None
    issued = p is not None and native_score >= rule["cutoff"]
    if (decision["status"] == "issue") != issued or (decision["p_correct"] or None) != (str(p) if p is not None else None):
        raise ValueError("independent issuance disagrees with A01")
    if issued and (proposal["x"], proposal["y"]) != (decision["x"], decision["y"]):
        raise ValueError("issued coordinate differs from admitted proposal")
    return max(score_error, weight_error)


def scenario(label, mask, baselines, proposals, decided):
    key = label["id"]
    pair = tuple(baselines[key, arm] for arm in ("B01", "B02"))
    prob = candidates(pair, mask)
    proposal, decision = proposals[key, "A01"], decided[key, "A01"]
    error = reproduce_proposal(prob, pair, proposal, decision)
    issued = decision["status"] == "issue"
    hit = issued and correct(decision, label)
    feasible = label["feasible"] == "1"
    score = float(decision["p_correct"]) if issued else None
    result = {"id": key, "feasible": int(feasible), "issued": int(issued), "correct": int(hit),
              "false_support": int(issued and not feasible), "wrong_issue": int(issued and not hit),
              "qualified_confidence": score, "confidence_error": score - hit if issued else None,
              "confidence_brier": (score - hit)**2 if issued else None, "route": proposal["reason"],
              "rgb_weight": float(proposal["rgb_weight"]) if proposal["rgb_weight"] else None,
              "oracle": int(any(correct(entry, label) for entry in (
                  *(baselines[key, name] for name in PLAN["oracle_arms"][:3]),
                  *(proposals[key, name] for name in PLAN["oracle_arms"][3:]))))}
    for name, candidate, value in zip(("rgb", "lwir"), pair, prob, strict=True):
        actual = correct(candidate, label)
        result[f"{name}_reliability"] = value
        result[f"{name}_reliability_error"] = value - actual if value is not None else None
        result[f"{name}_reliability_brier"] = (value - actual)**2 if value is not None else None
    return result, error


SUMS = ("feasible", "issued", "correct", "false_support", "wrong_issue", "oracle")
MEANS = ("qualified_confidence", "confidence_error", "confidence_brier", "rgb_weight",
         *(f"{name}_reliability{suffix}" for name in ("rgb", "lwir") for suffix in ("", "_error", "_brier")))
CONTRASTS = ("issued", "correct", "false_support", "wrong_issue", *MEANS)


def wilson(k, n):
    z = NormalDist().inv_cdf(1 - PLAN["nominal_alpha"] / 2)
    p = k / n
    base = 1 + z*z/n
    center = (p + z*z/(2*n)) / base
    half = z * math.sqrt(p*(1-p)/n + z*z/(4*n*n)) / base
    return [max(0, center - half), min(1, center + half)]


def summarize(rows):
    out = {key: sum(row[key] for row in rows) for key in SUMS}
    out["coverage"] = out["issued"] / len(rows)
    out["selective_error"] = out["wrong_issue"] / out["issued"] if out["issued"] else None
    out["routes"] = dict(Counter(row["route"] for row in rows))
    for key in MEANS:
        values = [row[key] for row in rows if row[key] is not None]
        out[key] = {"n": len(values), "mean": math.fsum(values)/len(values) if values else None}
    out["n"] = len(rows)
    return out


def paired(before, after, rng):
    # Compute differences on joint support for conditional quantities.
    size = len(before)
    indices = rng.integers(0, size, size=(PLAN["bootstrap_replicates"], size))
    findings = {}
    alpha = PLAN["nominal_alpha"] / 2
    for key in CONTRASTS:
        values = np.array([b[key] - a[key] if a[key] is not None and b[key] is not None else np.nan
                           for a, b in zip(before, after, strict=True)])
        valid = np.isfinite(values)
        if not valid.any():
            continue
        matched = values[indices]
        counts = np.isfinite(matched).sum(axis=1)
        draws = np.nansum(matched[counts > 0], axis=1) / counts[counts > 0]
        findings[key] = {"estimate": float(values[valid].mean()), "joint_n": int(valid.sum()),
                         "interval": np.quantile(draws, (alpha, 1-alpha)).tolist()}
    return findings


def run(pf1, m10, output):
    holdout = m10 / "holdout"
    frames = table(pf1 / "inference/frames.csv", ("id",))
    scene = table(pf1 / "scoring/scene.csv", ("id",))
    labels = table(holdout / "labels.csv", ("realization", "case"))
    baselines = table(holdout / "baselines.csv", ("id", "arm"))
    proposals = table(holdout / "proposals.csv", ("id", "arm"))
    decided = table(holdout / "issued.csv", ("id", "arm"))
    codes = np.load(pf1 / "inference/codes.npy", mmap_mode="r", allow_pickle=False)
    masks = np.load(pf1 / "inference/masks.npy", mmap_mode="r", allow_pickle=False)
    geometry = np.load(pf1 / "scoring/geometry.npy", mmap_mode="r", allow_pickle=False)
    metrics = json.loads((m10 / "results/metrics.json").read_text())
    ledgers = [(ledger, sorted({arm for _, arm in ledger})) for ledger in (baselines, proposals, decided)]
    rng = np.random.default_rng(PLAN["bootstrap_seed"])
    all_rows = defaultdict(list)
    control = Counter()
    max_error = 0
    lo, hi = PLAN["score_stratum_edges"]
    for rid in range(*PLAN["holdout_realizations"]):
        group = {name: labels[str(rid), name] for name in PLAN["scenario_roster"]}
        keys = {name: label["id"] for name, label in group.items()}
        ref, blind, shifted, distractor = (keys[k] for k in ("reference", "blind_future", "shift_tau", "distractor"))
        baseline_burden = float(scene[ref,]["issue_burden"])
        stratum = "low" if baseline_burden < lo else "high" if baseline_burden >= hi else "middle"
        control["changed_future_burden_blind"] += scene[ref,]["future_burden"] != scene[blind,]["future_burden"]
        for alt in (blind, distractor):
            if not same_frame(ref, alt, frames, codes, masks):
                raise ValueError("observational-equivalence input changed")
            for ledger, arms in ledgers:
                if any(stripped(ledger[ref, arm]) != stripped(ledger[alt, arm]) for arm in arms):
                    raise ValueError("observational-equivalence output changed")
        if stripped(group["reference"]) | {"case": "blind_future"} != stripped(group["blind_future"]):
            raise ValueError("blind future target truth changed at decision")
        if group["distractor"]["feasible"] != "0" or group["absent"]["feasible"] != "0":
            raise ValueError("negative-control opportunity unexpectedly feasible")
        if (stripped(frames[ref,]) != stripped(frames[shifted,])
                or not np.array_equal(geometry[int(ref)], geometry[int(shifted)])):
            raise ValueError("shift_tau control changed matched geometry or frame metadata")
        control["changed_current_detector_shift_tau"] += not np.array_equal(codes[int(ref)], codes[int(shifted)])
        control["changed_A01_score_or_weight_shift_tau"] += any(
            proposals[ref, "A01"][key] != proposals[shifted, "A01"][key] for key in ("score", "rgb_weight"))
        control["changed_selected_decision_shift_tau"] += any(
            decided[ref, "A01"][key] != decided[shifted, "A01"][key] for key in ("status", "x", "y", "reason"))
        for name, label in group.items():
            ident = label["id"]
            if tuple(int(frames[ident,][key]) for key in ("rgb_ms", "lwir_ms")) != (PLAN["decision_ms"],)*2:
                raise ValueError("unexpected clock in selected control")
            row, error = scenario(label, masks[int(ident)], baselines, proposals, decided)
            max_error = max(max_error, error)
            all_rows[name].append(row | {"realization": rid, "stratum": stratum,
                                         "baseline_present_burden": baseline_burden,
                                         "present_burden": float(scene[ident,]["issue_burden"]),
                                         "future_burden": float(scene[ident,]["future_burden"])})

    n = len(all_rows["reference"])
    if (control["changed_future_burden_blind"] != n or not control["changed_current_detector_shift_tau"]
            or not control["changed_A01_score_or_weight_shift_tau"]
            or max_error > PLAN["numerical_tolerance"]):
        raise ValueError("predeclared evidence gate missed")
    if any(row["issued"] for row in all_rows["absent"]):
        raise ValueError("unexpected absent-control support")
    summaries, contrasts = {}, {}
    for stratum in ("all", "low", "middle", "high"):
        selected = {name: [r for r in rows if stratum == "all" or r["stratum"] == stratum]
                    for name, rows in all_rows.items()}
        summaries[stratum] = {name: summarize(rows) for name, rows in selected.items()}
        contrasts[stratum] = {name: paired(selected["reference"], selected[name], rng)
                              for name in ("blind_future", "shift_tau", "distractor")}
    for name, row in summaries["all"].items():
        historic = metrics["metrics"]["A01"][name]
        if any(row[key] != historic[key] for key in ("n", "issued", "correct", "feasible")):
            raise ValueError("native score and independent audit disagree")
        if row["oracle"] != metrics["metrics"]["O01"][name]["correct"]:
            raise ValueError("native oracle and independent audit disagree")
    report = {"direct_T06_path": "absent", "T06_fusion_effect": "NOT YET TESTABLE",
              "PF1_blind_future_exact_pairs": n, "PF1_changed_outputs_Wilson95": wilson(0, n),
              "controls": dict(control), "max_reconstruction_error": max_error,
              "summaries": summaries, "contrasts": contrasts}
    with (output / "scores.json").open("x") as file:
        json.dump(report, file, indent=2, allow_nan=False)
        file.write("\n")
    with (output / "case-ledger.json").open("x") as file:
        json.dump(all_rows, file, indent=2, allow_nan=False)
        file.write("\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("pf1", "m10", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    run(args.pf1, args.m10, args.output)
