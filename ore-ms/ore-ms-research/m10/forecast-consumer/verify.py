"""Independently check exact decisions, receipt verdicts and replay files."""

import argparse
import csv
import difflib
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
VALIDATOR = HERE.parents[1] / "physics-sil/predictive-interface/contract.py"
# Expected adapter action, adapter reason, and independent frozen T08 status.
RULE = "t54-test-only-half-below-half"
EXPECTED = {
    "absent": ("passed_through", "missing_forecast", "UNAVAILABLE"),
    "digest_mismatch": ("passed_through", "forecast_digest", "REJECTED"),
    "disabled": ("passed_through", "disabled", "ADMITTED"),
    "invalid_payload": ("passed_through", "transmission_range", "REJECTED"),
    "labels_mutated": ("withheld", RULE, "ADMITTED"),
    "late": ("passed_through", "arrival_not_before_target_exposure", "UNAVAILABLE"),
    "m08_replay": ("retained", RULE, "ADMITTED"),
    "malformed": ("passed_through", "malformed_input", "REJECTED"),
    "missing_payload": ("passed_through", "missing_forecast", "REJECTED"),
    "missing_binding": ("passed_through", "missing_binding_or_receipt", "ADMITTED"),
    "no_proposal": ("passed_through", "no_issued_candidate", "ADMITTED"),
    "rejected_result": ("passed_through", "admission_result_mismatch", "ADMITTED"),
    "retained": ("retained", RULE, "ADMITTED"),
    "stale_observation": ("passed_through", "stale_observation", "UNAVAILABLE"),
    "stale": ("passed_through", "stale_forecast", "UNAVAILABLE"),
    "unrelated": ("passed_through", "baseline_candidate", "ADMITTED"),
    "withheld": ("withheld", RULE, "ADMITTED"),
    "wrong_association": ("passed_through", "candidate_association", "REJECTED"),
    "wrong_candidate": ("passed_through", "candidate_binding", "ADMITTED"),
    "wrong_clock": ("passed_through", "forecast_clock", "REJECTED"),
    "wrong_decision": ("passed_through", "candidate_binding", "ADMITTED"),
    "wrong_path": ("passed_through", "forecast_path", "REJECTED"),
    "wrong_policy": ("passed_through", "baseline_or_policy_binding", "ADMITTED"),
    "wrong_reset": ("passed_through", "forecast_realization", "REJECTED"),
    "wrong_result_digest": ("passed_through", "admission_result_mismatch", "ADMITTED"),
}


def check(condition, detail):
    if not condition:
        raise ValueError(detail)


def digest(contents):
    return hashlib.sha256(contents).hexdigest()


def files(root):
    return {path.relative_to(root).as_posix(): digest(path.read_bytes())
            for path in sorted(root.rglob("*")) if path.is_file()}


def binding_digest(receipt):
    identity = {name: value for name, value in receipt.items()
                if name not in {"arrival", "issue", "schema"}}
    content = json.dumps(identity, separators=(",", ":"), sort_keys=True).encode()
    return digest(content)


def validator(directory):
    args = [sys.executable, "-B", str(VALIDATOR), "policy.json", "receipt.json"]
    if (directory / "forecast.json").exists():
        args.append("forecast.json")
    result = subprocess.run(args, cwd=directory, capture_output=True, check=False)
    verdict = json.loads(result.stdout)
    check(not result.stderr and result.returncode == (2 if verdict["status"] == "REJECTED" else 0),
          f"{directory.name}: T08 invocation")
    return verdict


def verify_case(directory):
    name = directory.name
    action, reason, status = EXPECTED[name]
    baseline = (directory / "baseline.csv").read_bytes()
    result = (directory / "decision.csv").read_bytes()
    audit = json.loads((directory / "audit.json").read_bytes())
    t08 = validator(directory)
    check(t08["status"] == status, f"{name}: unexpected T08 result")
    expected_provenance = t08["forecast_sha256"] if action != "passed_through" else None
    check(audit == {"action": action, "reason": reason, "forecast_sha256": expected_provenance},
          f"{name}: adapter audit")
    before, = csv.DictReader(io.StringIO(baseline.decode()))
    receipt = json.loads((directory / "receipt.json").read_bytes())
    if action in {"retained", "withheld"} or name == "no_proposal":
        forecast = (directory / "forecast.json").read_bytes()
        binding = json.loads((directory / "binding.json").read_bytes())
        check(before["id"] == receipt["candidate_id"] == receipt["association"]["candidate_id"]
              and before["arm"] == "A01"
              and binding["candidate_identity_sha256"] == binding_digest(receipt)
              and binding["baseline_sha256"] == digest(baseline)
              and binding["policy_sha256"] == digest((directory / "policy.json").read_bytes())
              and t08["forecast_sha256"] == receipt["arrival"]["forecast_sha256"] == digest(forecast),
              f"{name}: claimed context does not bind")
        samples = sorted(json.loads(forecast)["distribution"]["samples"])
        if name == "no_proposal":
            check(before["status"] == "abstain" and before["x"] == before["y"] == ""
                  and len(samples) == 128 and samples[63] < 0.5,
                  f"{name}: expected a gate-triggering forecast and no proposal")
        else:
            check(len(samples) == 128 and (samples[63] < 0.5) == (action == "withheld"),
                  f"{name}: independent order-statistic check")
    if name in {"wrong_candidate", "wrong_decision", "unrelated"}:
        trusted = json.loads((directory / "binding.json").read_bytes())
        mismatch = (before["id"] != receipt["candidate_id"] if name == "unrelated"
                    else trusted["candidate_identity_sha256"] != binding_digest(receipt))
        check(mismatch, f"{name}: fixture failed to bind a different candidate or decision")
    if action == "withheld":
        after, = csv.DictReader(io.StringIO(result.decode()))
        check(before["status"] == "issue" and after == before | {
            "status": "abstain", "x": "", "y": "", "p_correct": "",
            "reason": "t54_test_forecast_withheld",
        }, f"{name}: unexpected decision diff")
    else:
        check(result == baseline, f"{name}: baseline bytes changed")
    return {"case": name, **audit, "t08": status, "t08_reason": t08["reason"],
            "baseline_sha256": digest(baseline), "decision_sha256": digest(result),
            "byte_identical": result == baseline}


def verify(primary, repeat, output):
    check({p.name for p in primary.iterdir()} == EXPECTED.keys(), "control roster")
    first = files(primary)
    check(first == files(repeat), "fresh process replay files or hashes differ")
    baseline_labels = files(primary / "withheld")
    mutated_labels = files(primary / "labels_mutated")
    check(baseline_labels.keys() == mutated_labels.keys()
          and {key for key in baseline_labels if baseline_labels[key] != mutated_labels[key]}
          == {"scorer-only.json"}, "future-label mutation changed other bytes")
    rows = [verify_case(primary / name) for name in sorted(EXPECTED)]
    output.mkdir()
    manifest = "".join(f"{value}  {name}\n" for name, value in first.items()).encode()
    (output / "RAW_SHA256SUMS.txt").write_bytes(manifest)
    (output / "controls.json").write_text(json.dumps({
        "controls": rows, "disposition": "CONTRACT PASS", "future_label_parity": True,
        "replay_byte_parity": True, "raw_file_count": len(first),
        "raw_manifest_sha256": digest(manifest),
    }, indent=2, sort_keys=True) + "\n")
    fixture = primary / "withheld"
    diff = difflib.unified_diff(
        (fixture / "baseline.csv").read_text().splitlines(keepends=True),
        (fixture / "decision.csv").read_text().splitlines(keepends=True),
        fromfile="A01/baseline.csv", tofile="T54/forecast-enabled.csv",
    )
    (output / "baseline-vs-treatment.diff").write_text("".join(diff))
    print(f"CONTRACT PASS: {len(rows)} cases and {len(first)} exact replay files")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("primary", "repeat", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    verify(args.primary, args.repeat, args.output)
