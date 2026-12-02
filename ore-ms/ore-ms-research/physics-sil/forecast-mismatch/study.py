"""Generate T06 held-out issues, sealed nominal forecasts, and separate outcomes."""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import random
import sys

import numpy as np
from scipy.special import expit

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
PLAN = json.loads((HERE / "plan.json").read_text())
CONFIG = json.loads((RESEARCH / "m08/config.json").read_text())
FEATURES = ("case", "realization", "split", "R_code", "G_code", "B_code", "lwir_code")
FORECASTS = ("case", "realization", "split", "method", "horizon_s", "status", "flags", "ess", "burden_samples")
CASE_IDS = tuple(range(PLAN["case_id_start"], PLAN["case_id_start"] + PLAN["cases"]))
LABELS = ("realization", "issue_burden", *PLAN["tau_s"])


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def verify_sources():
    for line in (HERE / "FROZEN_SHA256SUMS.txt").read_text().splitlines():
        expected, name = line.split(maxsplit=1)
        if digest(RESEARCH / name) != expected:
            raise ValueError(f"frozen source changed: {name}")


def dump(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write("\n")


def write_csv(path, fields, data):
    with path.open("x", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(fields)
        writer.writerows(data)


def normals(seed):
    return np.random.Generator(np.random.PCG64DXSM(seed)).standard_normal((len(CASE_IDS), 5))


def project(states, time_s):
    n = CONFIG["segments"]
    x = (np.arange(n) + .5) * CONFIG["length_m"] / n
    phase = (2 * np.pi / CONFIG["period_m"]) * (x - CONFIG["velocity_m_s"] * time_s)
    basis = np.stack((np.ones(n), np.cos(phase), np.sin(phase),
                      np.cos(2 * phase), np.sin(2 * phase)))
    scale = np.sqrt(np.repeat(CONFIG["weights"], [1, 2, 2]))
    return np.mean(expit((states * scale) @ basis), axis=1)


def add_native_import_paths():
    sys.path[:0] = [str(RESEARCH / "m08"), str(RESEARCH / "m07")]


def generate_issues(root):
    add_native_import_paths()
    from forward import AnalogNoise, CASES, code_observation, context

    root.mkdir(exist_ok=False, parents=True)
    current = normals(PLAN["initial_seed"]) * PLAN["stationary_sd"]
    model = CASES[PLAN["feature_case"]]
    values = project(current, 0)
    rows = []
    for index, (ident, burden) in enumerate(zip(CASE_IDS, values, strict=True)):
        seed = PLAN["detector_seed_start"] + 2 * index
        codes = code_observation(model, context(model), float(burden), AnalogNoise(seed), random.Random(seed + 1))
        rows.append((PLAN["feature_case"], ident, PLAN["split"], *codes))
    write_csv(root / "issues.csv", FEATURES, rows)


def issue(source, destination, guards=False):
    add_native_import_paths()
    from contract import FEATURES as NATIVE_FEATURES, FORECASTS as NATIVE_FORECASTS, rows
    from predict import forecast

    if (NATIVE_FEATURES, NATIVE_FORECASTS) != (FEATURES, FORECASTS):
        raise ValueError("native CSV contract differs")
    observed = list(rows(source, FEATURES))
    if [int(row["realization"]) for row in observed] != list(CASE_IDS):
        raise ValueError("incomplete issue roster")
    result = []
    selected = observed[:PLAN["declared_guard_cases"]] if guards else observed
    for row in selected:
        if row["case"] != PLAN["feature_case"] or row["split"] != PLAN["split"]:
            raise ValueError("unexpected case or split in the nominal issue file")
        if guards:
            row["case"] = "process_unknown"
        for values in forecast(row, PLAN["method"]):
            if values[0] == PLAN["horizon_s"]:
                result.append((row["case"], row["realization"], row["split"], PLAN["method"], *values))
    write_csv(destination, FORECASTS, result)


def seal(root):
    names = ("issues.csv", "forecasts.csv")
    dump(root / "forecast-lock.json", {"plan_sha256": digest(HERE / "plan.json"),
                                      "files": {name: digest(root / name) for name in names}})


def verify_lock(root):
    lock = json.loads((root / "forecast-lock.json").read_text())
    if (lock["plan_sha256"] != digest(HERE / "plan.json")
            or set(lock["files"]) != {"issues.csv", "forecasts.csv"}
            or any(digest(root / name) != pin for name, pin in lock["files"].items())):
        raise ValueError("forecast evidence lock mismatch")


def generate_truth(root):
    verify_lock(root)
    sigma = PLAN["stationary_sd"]
    t = PLAN["horizon_s"]
    initial = normals(PLAN["initial_seed"]) * sigma
    noise = normals(PLAN["innovation_seed"])
    values = [project(initial, 0)]
    states = []
    for tau in PLAN["tau_s"].values():
        decay = np.exp(-t / tau)
        future = decay * initial + sigma * np.sqrt(-np.expm1(-2 * t / tau)) * noise
        states.append(future)
        values.append(project(future, t))
    with (root / "states.npy").open("xb") as stream:
        np.save(stream, np.stack((initial, noise, *states)), allow_pickle=False)
    write_csv(root / "labels.csv", LABELS, zip(CASE_IDS, *values, strict=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("issues", "issue", "truth", "guard", "replay"))
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    verify_sources()
    root = args.evidence
    if args.stage == "issues":
        generate_issues(root)
    elif args.stage == "issue":
        issue(root / "issues.csv", root / "forecasts.csv")
        seal(root)
    elif args.stage == "truth":
        generate_truth(root)
    else:
        verify_lock(root)
        issue(root / "issues.csv", root / f"{args.stage}.csv", guards=args.stage == "guard")
