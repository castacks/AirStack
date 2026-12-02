"""Independently check the analytic replay and the recorded validator decisions."""

import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path

RESEARCH = Path(__file__).resolve().parents[2]

# Expectations are independent of the replay code and the T08 implementation.
EXPECTED = {
    "matched": ("ADMITTED", "causal_context"),
    "wrong_path": ("REJECTED", "issue_path"),
    "wrong_realization": ("REJECTED", "issue_realization"),
    "stale": ("UNAVAILABLE", "stale_observation"),
    "missing_arrival": ("UNAVAILABLE", "arrival_unwitnessed"),
    "future_input": ("REJECTED", "future_issue_input"),
    "altered_payload": ("REJECTED", "forecast_digest"),
    "wrong_observation_id": ("REJECTED", "candidate_association"),
}


def read(path):
    return json.loads(path.read_bytes())


def require(condition, message):
    if not condition:
        raise ValueError(message)


def one_row(path, fields):
    with path.open(newline="") as handle:
        reader = csv.DictReader(handle)
        require(reader.fieldnames == fields.split(), f"invalid columns in {path.name}")
        row, = reader
    return row


def audit_prefix(folder):
    fixture = read(RESEARCH / "offline-geometry-m08" / "fixture.json")
    public = read(folder / "public-issue-fixture.json")
    original, = [row for row in fixture["issues"] if row["realization"] == "ray10-001"]
    require(public == {
        "schema_version": fixture["schema_version"], "fixture_id": fixture["fixture_id"],
        "geometry": fixture["geometry"], "tick_period_ns": fixture["tick_period_ns"],
        "issues": [original],
    }, "issue projection differs from the pinned fixture")
    schedule = one_row(folder / "schedule.csv",
                       "case realization split path_m issue_tick target_tick issue_ns target_ns evaluate")
    issue = one_row(folder / "issues.csv", "case realization split R_code G_code B_code lwir_code")
    forecast = one_row(folder / "forecast.csv",
                       "case realization split method horizon_s status flags ess burden_samples")
    for row in (schedule, issue, forecast):
        require(tuple(row[key] for key in ("case", "realization", "split")) ==
                ("matched", "ray10-001", "qualification"), "inconsistent analytic realization key")

    length = math.dist(public["geometry"]["receiver_m"], public["geometry"]["source_m"])
    issue_tick = original["tick"]
    target_tick = issue_tick + 20
    period = public["tick_period_ns"]
    require(length == float(schedule["path_m"]) == 10 and period == 100_000_000 and
            [int(schedule[key]) for key in ("issue_tick", "target_tick", "issue_ns", "target_ns")] ==
            [issue_tick, target_tick, issue_tick * period, target_tick * period],
            "analytic schedule or geometry mismatch")
    codes = [int(issue[key]) for key in ("R_code", "G_code", "B_code", "lwir_code")]
    require(all(0 < code < 4095 for code in codes), "analytic issue codes are outside legal nonrail range")
    require((forecast["method"], forecast["horizon_s"], forecast["status"], forecast["flags"]) ==
            ("joint", "2", "conditioned", "") and 24 <= float(forecast["ess"]) <= 2048,
            "joint source row did not pass the numeric prefix")
    samples = json.loads(forecast["burden_samples"])
    require(len(samples) == 128 and all(0 <= b <= 1 for b in samples), "invalid burden samples")
    optics = read(RESEARCH / "m07" / "config.json")["optical"]
    projections = read(folder / "projections.json")
    specifications = {
        "RGB": (550, optics["rgb_floor"], optics["rgb_span"]),
        "LWIR": (11000, optics["lwir_floor"][1], optics["lwir_span"][1]),
    }
    require(set(projections) == set(specifications), "wrong projected modalities")
    for modality, (band, floor, span) in specifications.items():
        projection = projections[modality]
        reference = [math.exp(-length * (floor + span * b)) for b in samples]
        require(projection["band_nm"] == band and projection["samples"] == reference,
                f"wrong spectral projection for {modality}")
    return {"issue_codes": codes, "schedule_ns": [issue_tick * period, target_tick * period],
            "forecast_ess": float(forecast["ess"]), "numeric_projections": len(projections)}


def reference_control(policy, decision, payload_digest):
    """Independently adjudicate the deliberately isolated receipt defects."""
    observation = decision["observation"]
    canonical = json.dumps(observation, separators=(",", ":"), sort_keys=True).encode()
    if decision["association"]["observation_sha256"] != hashlib.sha256(canonical).hexdigest():
        return "REJECTED", "candidate_association"

    issue = decision["issue"]
    for item in issue["inputs"]:
        origin = item["observation"]
        if item["path_sha256"] != policy["path_digests"][origin["modality"]]:
            return "REJECTED", "issue_path"
        if origin["realization_id"] != observation["realization_id"]:
            return "REJECTED", "issue_realization"
        if origin["available_ns"] > issue["time_ns"]:
            return "REJECTED", "future_issue_input"

    receipt = decision["arrival"]
    if receipt is None:
        return "UNAVAILABLE", "arrival_unwitnessed"
    if receipt["forecast_sha256"] != payload_digest:
        return "REJECTED", "forecast_digest"
    if decision["decision_ns"] > observation["end_ns"] + policy["max_observation_age_ns"]:
        return "UNAVAILABLE", "stale_observation"
    return "ADMITTED", "causal_context"


def audit_controls(folder, modality):
    observed = Counter()
    require({path.name for path in folder.iterdir()} == EXPECTED.keys(), "unexpected case roster")
    for case, (status, reason) in EXPECTED.items():
        root = folder / case
        payload = (root / "forecast.json").read_bytes()
        forecast = json.loads(payload)
        decision = read(root / "decision.json")
        require(forecast["modality"] == decision["observation"]["modality"] == modality,
                f"wrong control modality in {case}")
        actual_digest = hashlib.sha256(payload).hexdigest()
        require(reference_control(read(root / "policy.json"), decision, actual_digest) == (status, reason),
                f"control inputs do not exercise the expected defect in {modality}/{case}")
        admitted = status == "ADMITTED"
        require(read(root / "result.json") == {
            "status": status, "reason": reason,
            "context": "eligible" if admitted else "current_evidence_only",
            "forecast_sha256": actual_digest if admitted else None,
        }, f"unexpected result in {modality}/{case}")
        require(int((root / "exit-code.txt").read_text()) == (2 if status == "REJECTED" else 0),
                f"wrong validator exit in {modality}/{case}")
        observed[status] += 1
    return dict(observed)


def audit(folder):
    prefix = audit_prefix(folder / "prefix")
    inventory = read(folder / "receipt-preflight.json")
    require(inventory["receipt_verdict"] == {"RGB": "BLOCKED", "LWIR": "BLOCKED"} and
            inventory["realization"] == "ray10-001" and len(inventory["missing_evidence"]) == 4,
            "preflight altered the case or claimed unsupported receipt provenance")
    require({entry.name for entry in folder.iterdir()} ==
            {"prefix", "receipt-preflight.json", "authored-controls", "SOURCE_SHA256SUMS.txt"},
            "unexpected evidence layout")
    outcomes = {sensor: audit_controls(folder / "authored-controls" / sensor, sensor)
                for sensor in ("RGB", "LWIR")}
    return {
        "verdict": "BLOCKED", "genuine_receipts_submitted": 0, "genuine_modalities_matched": 0,
        "prefix": prefix, "authored_control_outcomes": outcomes,
        "invalid_controls_eligible": sum(result["ADMITTED"] - 1 for result in outcomes.values()),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.output), indent=2, sort_keys=True))
