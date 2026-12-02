"""Replay the admissible analytic prefix and exercise frozen T08 receipt controls."""

import argparse
import hashlib
import importlib.util
import json
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
FIXTURE = RESEARCH / "offline-geometry-m08"
T08 = HERE.parent / "predictive-interface"
ISSUE_ID = "ray10-001"
MODALITIES = ("RGB", "LWIR")
CONTROLS = ("matched", "wrong_path", "wrong_realization", "stale", "missing_arrival",
            "future_input", "altered_payload", "wrong_observation_id")


def read(path):
    return json.loads(path.read_bytes())


def write(path, value):
    path.write_text(json.dumps(value, sort_keys=True, indent=2) + "\n")


def verify_sources():
    pin_file = HERE / "SOURCE_SHA256SUMS.txt"
    manifests = [(RESEARCH, pin_file)]
    for record in pin_file.read_text().splitlines():
        _, name = record.split(maxsplit=1)
        file = RESEARCH / name
        if file.name == "PACKAGE_SHA256SUMS.txt":
            manifests.append((file.parent, file))
    for root, manifest in manifests:
        for record in manifest.read_text().splitlines():
            expected, name = record.split(maxsplit=1)
            if hashlib.sha256((root / name).read_bytes()).hexdigest() != expected:
                raise ValueError(f"source digest mismatch for {root / name}")


def replay_prefix(folder):
    # Retain the pre-existing geometry and one issue. The workers never receive the future seed.
    source = read(FIXTURE / "fixture.json")
    spec, = (row for row in source["issues"] if row["realization"] == ISSUE_ID)
    public = {key: source[key] for key in ("schema_version", "fixture_id", "geometry", "tick_period_ns")}
    public["issues"] = [{key: spec[key] for key in
                         ("realization", "tick", "initial_seed", "rgb_seed", "lwir_seed")}]
    folder.mkdir()
    write(folder / "public-issue-fixture.json", public)
    command = [sys.executable, "-IB", str(HERE / "producer.py"), str(folder)]
    subprocess.run(command, cwd=folder, check=True)
    subprocess.run([*command, "--forecast-from", str(folder / "issues.csv")], cwd=folder, check=True)

    retained = read(FIXTURE / "qualification.json")["manifest_integrity"]["baseline_manifest"]
    return {
        "fixture_id": public["fixture_id"],
        "realization": ISSUE_ID,
        "retained_artifacts": sorted(retained["artifacts_sha256"]),
        "missing_evidence": [
            "witnessed_issue_exposures_and_per_modality_ray_bindings",
            "rgb_and_lwir_target_exposure_payloads_and_candidate_ray_bindings",
            "shared_epoch_and_realization_update_witness",
            "independently_witnessed_pre_exposure_forecast_arrival",
        ],
        "receipt_verdict": {modality: "BLOCKED" for modality in MODALITIES},
    }


def fixture_module():
    spec = importlib.util.spec_from_file_location("t08_authored_controls", T08 / "test_contract.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def control(folder, cases, modality, name):
    # Only the inherited parser controls receive authored receipt fields.
    policy, decision, forecast = cases.fixture(modality)
    source = decision["issue"]["inputs"][0]
    if name == "wrong_path":
        source["path_sha256"] = policy["path_digests"]["LWIR"]
    elif name == "wrong_realization":
        source["observation"]["realization_id"] = "different-realization"
    elif name == "stale":
        decision["decision_ns"] = decision["observation"]["end_ns"] + policy["max_observation_age_ns"] + 1
    elif name == "missing_arrival":
        decision["arrival"] = None
    elif name == "future_input":
        source["observation"]["available_ns"] = decision["issue"]["time_ns"] + 1
    elif name == "wrong_observation_id":
        decision["observation"]["id"] = "different-observation"
    payload = cases.serialized(forecast)
    if name == "altered_payload":
        payload += b"\n"

    folder.mkdir(parents=True)
    policy_path, decision_path, forecast_path = [folder / name for name in
                                                 ("policy.json", "decision.json", "forecast.json")]
    policy_path.write_bytes(cases.serialized(policy))
    decision_path.write_bytes(cases.serialized(decision))
    forecast_path.write_bytes(payload)
    result = subprocess.run(
        [sys.executable, "-IB", str(T08 / "contract.py"), str(policy_path),
         str(decision_path), str(forecast_path)],
        cwd=folder, capture_output=True, check=False,
    )
    if result.stderr or not result.stdout:
        raise RuntimeError(f"validator did not return a receipt result for {modality}/{name}")
    (folder / "result.json").write_bytes(result.stdout)
    (folder / "exit-code.txt").write_text(f"{result.returncode}\n")


def run(folder):
    verify_sources()
    folder.mkdir()
    (folder / "SOURCE_SHA256SUMS.txt").write_bytes((HERE / "SOURCE_SHA256SUMS.txt").read_bytes())
    inventory = replay_prefix(folder / "prefix")
    write(folder / "receipt-preflight.json", inventory)
    cases = fixture_module()
    for modality in MODALITIES:
        for name in CONTROLS:
            control(folder / "authored-controls" / modality / name, cases, modality, name)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new evidence directory")
    args = parser.parse_args()
    run(args.output.resolve())
