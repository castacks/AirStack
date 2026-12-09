"""Run the candidate adapter on fixed authored controls and retain exact bytes."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
FIXTURES = HERE / "fixtures"
CONTEXT = ("binding", "policy", "receipt", "forecast", "admission")


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def case(root, name, edit=None, *, enabled=True, baseline="101", label=None):
    target = root / name
    target.mkdir()
    decision = (FIXTURES / f"{baseline}.csv").read_bytes()
    (target / "baseline.csv").write_bytes(decision)
    inputs = {key: (FIXTURES / f"{key}.json").read_bytes() for key in CONTEXT}
    if edit:
        edit(inputs, decision)
    if label is not None:
        (target / "scorer-only.json").write_bytes(encode(label))
    args = [sys.executable, "-B", str(HERE / "consume.py"), "baseline.csv", "decision.csv", "audit.json"]
    if enabled:
        args.append("--enable-test-gate")
    for key, content in inputs.items():
        (target / f"{key}.json").write_bytes(content)
        args.extend((f"--{key}", f"{key}.json"))
    subprocess.run(args, cwd=target, check=True)


def change(inputs, name, **fields):
    value = json.loads(inputs[name])
    value.update(fields)
    inputs[name] = encode(value)


def reseal(inputs):
    receipt = json.loads(inputs["receipt"])
    receipt["arrival"]["forecast_sha256"] = sha(inputs["forecast"])
    inputs["receipt"] = encode(receipt)
    inputs.pop("admission", None)


def arrival(inputs, _baseline, *, time):
    receipt = json.loads(inputs["receipt"])
    receipt["arrival"]["received_ns"] = time
    inputs["receipt"] = encode(receipt)


def absent(inputs, _baseline):
    inputs.pop("forecast")
    inputs.pop("admission")
    change(inputs, "receipt", arrival=None)


def stale(inputs, _baseline):
    change(inputs, "policy", max_issue_age_ns=2_000_000_000)
    change(inputs, "binding", policy_sha256=sha(inputs["policy"]))


def altered_forecast(inputs, _baseline, **fields):
    change(inputs, "forecast", **fields)
    reseal(inputs)


def retained(inputs, _baseline):
    forecast = json.loads(inputs["forecast"])
    forecast["distribution"]["samples"][-1] = 0.5
    inputs["forecast"] = encode(forecast)
    reseal(inputs)


def rebind_row(inputs, baseline):
    change(inputs, "binding", baseline_sha256=sha(baseline))


def candidate_receipt(inputs, candidate, *, bind):
    receipt = json.loads(inputs["receipt"])
    receipt["candidate_id"] = receipt["association"]["candidate_id"] = candidate
    inputs["receipt"] = encode(receipt)
    if bind:
        fields = ("candidate_id", "clock_id", "decision_ns", "observation", "path", "association")
        change(inputs, "binding", candidate_identity_sha256=sha(encode({k: receipt[k] for k in fields})))


def no_proposal(inputs, baseline):
    rebind_row(inputs, baseline)
    candidate_receipt(inputs, "103", bind=True)


def wrong_candidate(inputs, _baseline):
    candidate_receipt(inputs, "102", bind=False)


def wrong_association(inputs, _baseline):
    receipt = json.loads(inputs["receipt"])
    receipt["association"]["candidate_id"] = "102"
    inputs["receipt"] = encode(receipt)


def wrong_decision(inputs, _baseline):
    change(inputs, "receipt", decision_ns=3_011_000_000)


def invalid_json(inputs, _baseline):
    inputs["forecast"] = b'{"broken":'
    reseal(inputs)


def bad_distribution(inputs, _baseline):
    forecast = json.loads(inputs["forecast"])
    forecast["distribution"]["samples"][0] = 1.01
    inputs["forecast"] = encode(forecast)
    reseal(inputs)


def m08_replay(inputs, _baseline):
    source = (FIXTURES / "m08-forecast.csv").read_bytes()
    row, = csv.DictReader(source.decode().splitlines())
    codes, = csv.DictReader((FIXTURES / "m08-issues.csv").read_text().splitlines())
    receipt = json.loads(inputs["receipt"])
    receipt["observation"]["realization_id"] = row["realization"]
    receipt["association"]["observation_sha256"] = sha(encode(receipt["observation"]))
    for item, names in zip(receipt["issue"]["inputs"],
                           (("R_code", "G_code", "B_code"), ("lwir_code",)), strict=True):
        item["observation"]["realization_id"] = row["realization"]
        item["observation"]["payload_sha256"] = sha(encode([int(codes[name]) for name in names]))
    inputs["receipt"] = encode(receipt)
    m08 = HERE.parents[1] / "m08"
    model_pins = {"model_sha256": sha((m08 / "PACKAGE_SHA256SUMS.txt").read_bytes()),
                  "config_sha256": sha((m08 / "config.json").read_bytes())}
    change(inputs, "policy", **model_pins)
    forecast = json.loads(inputs["forecast"])
    forecast["distribution"]["samples"] = json.loads(
        (FIXTURES / "m08-projections.json").read_bytes())["RGB"]["samples"]
    inputs["forecast"] = encode(forecast)
    change(inputs, "forecast", **model_pins, realization_id=row["realization"],
           ess=float(row["ess"]), source_row_sha256=sha(source.splitlines(keepends=True)[1]),
           input_sha256=[sha(encode(item)) for item in receipt["issue"]["inputs"]])
    reseal(inputs)
    candidate_receipt(inputs, "101", bind=True)
    change(inputs, "binding", policy_sha256=sha(inputs["policy"]))


def main(output):
    output.mkdir()
    case(output, "disabled", enabled=False)
    case(output, "absent", absent)
    case(output, "missing_payload", lambda inputs, _: inputs.pop("forecast"))
    case(output, "late", lambda inputs, row: arrival(inputs, row, time=2_999_000_000))
    case(output, "stale", stale)
    case(output, "stale_observation", lambda inputs, _: change(inputs, "receipt", decision_ns=3_020_000_001))
    case(output, "wrong_policy", lambda inputs, _: change(inputs, "policy", max_observation_age_ns=99_000_000))
    case(output, "wrong_candidate", wrong_candidate)
    case(output, "wrong_association", wrong_association)
    case(output, "wrong_decision", wrong_decision)
    case(output, "wrong_path", lambda inputs, row: altered_forecast(inputs, row, path_sha256="0"*64))
    case(output, "wrong_reset", lambda inputs, row: altered_forecast(inputs, row, realization_id="other"))
    case(output, "wrong_clock", lambda inputs, row: altered_forecast(inputs, row, clock_id="other"))
    case(output, "malformed", invalid_json)
    case(output, "invalid_payload", bad_distribution)
    case(output, "digest_mismatch", lambda inputs, _: change(inputs, "forecast", ess=33))
    case(output, "rejected_result", lambda inputs, _: change(inputs, "admission", status="REJECTED"))
    case(output, "wrong_result_digest", lambda inputs, _: change(inputs, "admission", forecast_sha256="0"*64))
    case(output, "missing_binding", lambda inputs, _: inputs.pop("binding"))
    case(output, "unrelated", rebind_row, baseline="102")
    case(output, "no_proposal", no_proposal, baseline="103")
    case(output, "withheld", label={"target_present": True, "x": 16})
    case(output, "labels_mutated", label={"target_present": False, "x": 99})
    case(output, "retained", retained)
    case(output, "m08_replay", m08_replay)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
