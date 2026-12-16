"""Run one T87 issue-to-decision record and frozen refusal/positive controls."""
from copy import deepcopy
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

from adapter import (HERE, P, PF, PF1, ROOT, analytical_projection, camera_and_hits,
                     format_codes, pf1_observation, t87, verify_geometry)

M08 = ROOT / "m08"
M09 = ROOT / "m09"
M10 = ROOT / "m10/experiment"
T54 = ROOT / "m10/forecast-consumer"
T08 = HERE.parent / "predictive-interface/contract.py"
SCHEMA = "m11-sil-t08.v1"
CLOCK = P["clock"]
ISSUE = ("case", "realization", "split", "R_code", "G_code", "B_code", "lwir_code")
MODALITIES = ("RGB", "LWIR")


def encoded(data):
    return json.dumps(data, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def sha(data):
    return hashlib.sha256(data).hexdigest()


def digest(path):
    return sha(path.read_bytes())


def write_json(path, record):
    path.write_bytes(encoded(record))


def rows(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def csv_file(path, fields, records):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def run(script, *arguments, expect=0):
    proc = subprocess.run([sys.executable, "-B", str(script), *map(str, arguments)],
                          capture_output=True, check=False)
    if proc.returncode != expect or proc.stderr:
        raise RuntimeError((script.name, proc.returncode, proc.stderr.decode()))
    return proc.stdout


def exposure(modality, phase, payload):
    issue = phase == "issue"
    end = CLOCK["issue_exposure_end_ns" if issue else "target_exposure_end_ns"]
    available = CLOCK["issue_available_ns" if issue else "target_available_ns"]
    start = end - CLOCK["rgb_exposure_ns"] if modality == "RGB" else end
    return {
        "id": f"{phase}-{modality}", "realization_id": P["primary"]["realization"],
        "clock_id": CLOCK["id"], "modality": modality, "frame_id": f"{modality}.optical",
        "start_ns": start, "end_ns": end, "available_ns": available,
        "payload_sha256": digest(payload),
    }


def optical_path(modality, length, output):
    # M04 optical axes x-right, y-down, z-forward. Map to M08 longitudinal X.
    transform = {"source": f"{modality}.optical", "target": "receiver",
                 "rotation": [[0, 0, 1], [1, 0, 0], [0, 1, 0]], "origin_m": [0, 0, 0]}
    path = {"id": f"{modality}-ray-{length:g}m", "modality": modality, "world_frame": "receiver",
            "transform_sha256": sha(encoded(transform)), "origin_m": [0, 0, 0],
            "end_m": [length, 0, 0]}
    write_json(output / f"{modality}-transform.json", transform)
    return path


def observe_issue(output, rng):
    inputs = P["primary"]
    raw = t87.render(inputs["foreground_present"], inputs["burden"], rng)
    codes, masks = format_codes(raw["codes"], raw["first"] != "")
    row, col = inputs["issue_roi_row_col"]
    if (raw["first"][row, col] != "target" or
            abs(raw["length"][row, col] - 10) > P["tolerances"]["frozen_path_abs_m"] or
            not np.all(masks[row, col] == 1)):
        raise AssertionError("primary issue ray or codes unavailable")
    np.save(output / "issue-native.npy", raw["codes"], allow_pickle=False)
    np.save(output / "issue-mask.npy", masks, allow_pickle=False)
    return codes[row, col]


def infer_issue(output, codes):
    case = P["primary"]
    issue = dict(zip(ISSUE, (case["m09_m08_case"], case["realization"], "holdout",
                            *(int(value) for value in codes)), strict=True))
    source = output / "issue.csv"
    csv_file(source, ISSUE, [issue])
    checkpoint_dir = output / "checkpoint"
    checkpoint_dir.mkdir()
    checkpoint = M09 / "checkpoints/physics-768-901.json"
    (checkpoint_dir / checkpoint.name).write_bytes(checkpoint.read_bytes())
    positive, = rows(T54 / "fixtures/m08-issues.csv")
    control = output / "positive-m09.csv"
    csv_file(control, ISSUE, [dict(positive, split="holdout")])
    run(M09 / "infer.py", source, checkpoint_dir, output / "m09.csv")
    run(M09 / "infer.py", control, checkpoint_dir, output / "m09-control.csv")
    run(M08 / "predict.py", source, output / "m08.csv")
    run(HERE.parent / "receipt-replay/producer.py", output,
        "--forecast-from", T54 / "fixtures/m08-issues.csv")
    # This control regenerates the exact pre-existing M08 +2 s issue bytes.
    assert (output / "forecast.csv").read_bytes() == (T54 / "fixtures/m08-forecast.csv").read_bytes()
    primary_m09, = rows(output / "m09.csv")
    positive_m09 = rows(output / "m09-control.csv")
    primary_m08, = [row for row in rows(output / "m08.csv") if row["horizon_s"] == "2"]
    assert (primary_m09["status"], primary_m09["flags"]) == ("abstain", "domain_unknown")
    assert len(positive_m09) == 3 and all(row["status"] == "issued" for row in positive_m09)
    assert (primary_m08["status"], primary_m08["flags"]) == ("abstain", "out_of_domain")
    assert not any(primary_m08[field] for field in ("ess", "burden_samples"))
    return {"issue": issue, "issue_sha256": digest(source), "checkpoint_sha256": digest(checkpoint),
            "m09": primary_m09, "m09_control": positive_m09, "m08_h2": primary_m08,
            "m08_h2_control_sha256": digest(output / "forecast.csv"),
            "publication": "withheld_out_of_domain", "forecast_arrival": None}


def observe_and_decide(output, rng):
    case = P["primary"]
    _, xy, first, path, projected, native, codes, masks = pf1_observation(case["burden"], rng)
    geometry = verify_geometry(xy, first, path, projected, False)
    _, oc_xy, oc_first, oc_path, oc_projected = camera_and_hits(True)
    foreground = verify_geometry(oc_xy, oc_first, oc_path, oc_projected, True)
    assert (geometry["center_path_m"], foreground["center_path_m"]) == (10., 4.)
    scorer = output / "scorer-geometry.npz"
    truth = analytical_projection(False)
    np.savez_compressed(scorer, first_hit=truth[1], path_m=truth[2], projected_target=truth[3])
    raster, stage = output / "raster", output / "a01"
    raster.mkdir()
    stage.mkdir()
    np.save(output / "candidate-native.npy", native, allow_pickle=False)
    np.save(raster / "codes.npy", np.stack([codes, codes]), allow_pickle=False)
    np.save(raster / "masks.npy", np.stack([masks, masks]), allow_pickle=False)
    age_ms = (CLOCK["decision_ns"] - CLOCK["target_exposure_end_ns"]) // 1_000_000
    stamp = PF["decision_ms"] - age_ms
    base = dict(id=case["id"], split="holdout", rgb_ms=stamp, lwir_ms=stamp,
                registration_valid=1, range_m="", material_qualified=0)
    csv_file(raster / "frames.csv", tuple(base), [base, dict(base, id="1", rgb_ms=1900, lwir_ms=1900)])
    run(PF1 / "baseline.py", raster, output / "frontends.csv")
    fronts = rows(output / "frontends.csv")
    candidates = [record for record in fronts if record["arm"] in ("B01", "B02")]
    csv_file(stage / "candidates.csv", tuple(candidates[0]), candidates)
    for file in ("frames.csv", "masks.npy"):
        (stage / file).write_bytes((raster / file).read_bytes())
    run(M10 / "isolate.py", stage, M10 / "evidence/deployment.json", output / "a01.csv",
        "--issue", "--deny-read", scorer)
    a01 = [record for record in rows(output / "a01.csv") if record["arm"] == "A01"]
    primary, stale = a01
    assert stale["status"] == "abstain" and stale["reason"] == "no_candidate"
    baseline = output / "baseline.csv"
    csv_file(baseline, tuple(primary), [primary])
    center_error = None
    if primary["status"] == "issue":
        center_error = float(np.hypot(float(primary["x"])-16, float(primary["y"])-12))
    summary = {"geometry": geometry, "foreground_geometry_control": foreground,
               "scorer_sha256": digest(scorer), "scorer_access_denied": True,
               "projection": {"grid_wh": PF["grid"], "focal_px": PF["focal_px"],
                              "shared_center_px": [16, 12]},
               "frontends": fronts, "primary_a01": primary, "stale_a01": stale,
               "center_error_px": center_error,
               "baseline_sha256": digest(baseline), "stamp_ms": stamp,
               "candidate_native_sha256": digest(output / "candidate-native.npy"),
               "candidate_codes_sha256": digest(raster / "codes.npy"),
               "candidate_masks_sha256": digest(raster / "masks.npy")}
    return summary, codes


def admission_primary(output, issue_codes, decision_codes, observed):
    paths = {modality: optical_path(modality, 10, output) for modality in MODALITIES}
    path_digests = {modality: sha(encoded(path)) for modality, path in paths.items()}
    policy = dict(P["policy"], schema=SCHEMA, clock_id=CLOCK["id"], world_frame="receiver",
                  sensor_frames={m: f"{m}.optical" for m in MODALITIES}, path_digests=path_digests,
                  model_sha256=digest(M08 / "PACKAGE_SHA256SUMS.txt"),
                  config_sha256=digest(M08 / "config.json"))
    issue_inputs, current = [], {}
    for modality, channels in (("RGB", slice(0, 3)), ("LWIR", slice(3, 4))):
        issue_payload = output / f"issue-{modality}.npy"
        target_payload = output / f"target-{modality}.npy"
        np.save(issue_payload, issue_codes[channels], allow_pickle=False)
        np.save(target_payload, decision_codes[..., channels], allow_pickle=False)
        pre = exposure(modality, "issue", issue_payload)
        current[modality] = exposure(modality, "candidate", target_payload)
        association = {"observation_id": pre["id"], "pixel_row_col": [12, 16],
                       "payload_sha256": pre["payload_sha256"], "path": paths[modality]}
        write_json(output / f"issue-{modality}-geometry.json", association)
        issue_inputs.append({"observation": pre, "path_sha256": path_digests[modality],
                             "bound_ns": CLOCK["issue_available_ns"],
                             "association_sha256": sha(encoded(association))})
    primary = observed["primary_a01"]
    paired_centers = [r for r in observed["frontends"] if r["id"] == primary["id"]
                      and r["arm"] in ("B01", "B02")]
    center_tol = P["tolerances"]["candidate_center_abs_px"]
    path, association = None, None
    if (observed["center_error_px"] is not None and observed["center_error_px"] <= center_tol and
            len(paired_centers) == 2 and all(r["x"] and
            np.hypot(float(r["x"])-16, float(r["y"])-12) <= center_tol for r in paired_centers)):
        path = paths["RGB"]
        association = {"candidate_id": primary["id"],
                       "observation_sha256": sha(encoded(current["RGB"])),
                       "path_sha256": path_digests["RGB"],
                       "registered_ns": CLOCK["path_registered_ns"],
                       "bound_ns": CLOCK["decision_ns"],
                       "evidence_sha256": observed["baseline_sha256"]}
    receipt = {"schema": SCHEMA, "clock_id": CLOCK["id"], "decision_ns": CLOCK["decision_ns"],
               "candidate_id": primary["id"], "observation": current["RGB"], "path": path,
               "association": association, "issue": {"id": "t88-issue", "time_ns": CLOCK["cutoff_ns"],
                                                      "inputs": issue_inputs}, "arrival": None}
    write_json(output / "policy.json", policy)
    write_json(output / "decision.json", receipt)
    verdict = json.loads(run(T08, output / "policy.json", output / "decision.json"))
    assert verdict["status"] == "UNAVAILABLE"
    assert verdict["reason"] == ("missing_forecast" if path is not None else "missing_candidate_path")
    write_json(output / "admission.json", verdict)
    return {"policy": policy, "decision_context": receipt, "target_modalities": current,
            "registered_geometric_paths": paths, "admission": verdict}


def consumer(output, name, baseline, *args):
    decision, audit = output / f"{name}-decision.csv", output / f"{name}-audit.json"
    run(T54 / "consume.py", baseline, decision, audit, *args)
    return {"audit": json.loads(audit.read_bytes()), "decision": rows(decision),
            "baseline_byte_parity": decision.read_bytes() == baseline.read_bytes()}


def controls(output):
    baseline = output / "baseline.csv"
    disabled = consumer(output, "disabled", baseline)
    missing = consumer(output, "missing", baseline, "--enable-test-gate")
    assert disabled["baseline_byte_parity"] and missing["baseline_byte_parity"]
    assert disabled["audit"]["reason"] == "disabled" and missing["audit"]["reason"] == "missing_forecast"

    orig = T54 / "fixtures"
    policy_path, decision_path = orig / "policy.json", orig / "receipt.json"
    supported = json.loads(run(T08, policy_path, decision_path, orig / "forecast.json"))
    assert supported["status"] == "ADMITTED" and supported["forecast_sha256"] == digest(orig / "forecast.json")
    decision = deepcopy(json.loads(decision_path.read_bytes()))
    forecast = json.loads((orig / "forecast.json").read_bytes())
    short_path = dict(decision["path"], id="foreground-control", end_m=[4, 0, 0])
    forecast["path_sha256"] = sha(encoded(short_path))
    forecast_path = output / "mismatch-forecast.json"
    write_json(forecast_path, forecast)
    decision["arrival"]["forecast_sha256"] = digest(forecast_path)
    mismatch_path = output / "mismatch-receipt.json"
    write_json(mismatch_path, decision)
    rejected = json.loads(run(T08, policy_path, mismatch_path, forecast_path, expect=2))
    assert rejected["status"] == "REJECTED" and rejected["reason"] == "forecast_path"
    invalid = consumer(output, "mismatch", orig / "101.csv", "--enable-test-gate", "--binding",
                       orig / "binding.json", "--policy", policy_path, "--receipt",
                       mismatch_path, "--forecast", forecast_path)
    assert invalid["baseline_byte_parity"] and invalid["audit"]["reason"] == "forecast_path"
    qualified = consumer(output, "frozen-positive", orig / "101.csv", "--enable-test-gate",
                         "--binding", orig / "binding.json", "--policy", policy_path,
                         "--receipt", decision_path, "--forecast", orig / "forecast.json")
    assert qualified["audit"]["action"] == "withheld" and qualified["decision"][0]["status"] == "abstain"
    return {"disabled": disabled, "missing": missing,
            "spatial_mismatch": {"short_path": short_path, "t08": rejected, "t54": invalid},
            "frozen_positive": {"t08": supported, "t54": qualified}}


def optical_scenario():
    config = json.loads((ROOT / "m07/config.json").read_text())["optical"]
    burden = P["primary"]["burden"]
    wavelengths = [0.55, 11.]
    ext = t87.cross_sections(wavelengths, t87.FOG["median_radius_um"][1],
                             t87.FIX["gauss_order_log_radius"])[0]
    tau = 10 * burden * t87.FOG["beta550_per_burden_m_inv"][1] * ext / ext[0]
    return {"support_m": 10, "bands_um": wavelengths, "scenario_burden": burden,
            "t87_tau": tau.tolist(), "t87_direct_transmission": np.exp(-tau).tolist(),
            "m08_model_direct_transmission_at_same_input": np.exp(-10*np.array([
                config["rgb_floor"]+config["rgb_span"]*burden,
                config["lwir_floor"][1]+config["lwir_span"][1]*burden])).tolist(),
            "forecast_target": "frozen M08 10 m path-average burden and fixed-model 550 nm/11 um direct transmission",
            "transfer_assumption": "T87 scenario extinction only, no primary forecast distribution"}


def main(output):
    output.mkdir()
    rng = np.random.default_rng(P["primary"]["seed"])
    events = {"start_ns": time.monotonic_ns()}
    issue = observe_issue(output, rng)
    events["issue_samples_generated_ns"] = time.monotonic_ns()
    forecast = infer_issue(output, issue)
    events["forecast_status_read_ns"] = time.monotonic_ns()
    observation, candidate = observe_and_decide(output, rng)
    events["candidate_observation_and_a01_complete_ns"] = time.monotonic_ns()
    primary = admission_primary(output, issue, candidate, observation)
    result = {"schema": "ore-ms.t88.receipt.v1", "protocol_sha256": digest(HERE / "protocol.json"),
              "baseline": P["baseline"], "issue_chain": forecast, "candidate_chain": observation,
              "primary_t08": primary, "optical_scenario": optical_scenario(),
              "controls": controls(output), "disposition": "C",
              "first_blocker": "unqualified_T87_to_M07_detector_likelihood"}
    events["end_ns"] = time.monotonic_ns()
    (output / "software-events.json").write_text(json.dumps(events, indent=2)+"\n")
    (output / "receipt.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
