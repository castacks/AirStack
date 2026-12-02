"""Offline validation of the M11-SIL-T08 candidate forecast envelope."""

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path

SCHEMA = "m11-sil-t08.v1"
BAND_NM = {"RGB": 550, "LWIR": 11000}
SCOPE = "conditional_state_process_fixed_parameters"
SAMPLES = 128
MIN_ESS = 24
BANK_SIZE = 2048
MAX_NS = 2**63 - 1
HORIZON_NS = 2_000_000_000


class Invalid(ValueError):
    """Structured evidence violates the contract."""


def require(condition, reason):
    if not condition:
        raise Invalid(reason)


def obj(value, fields):
    require(isinstance(value, dict) and value.keys() == set(fields.split()), "schema_fields")
    return value


def envelope(value, fields):
    obj(value, f"schema {fields}")
    require(value["schema"] == SCHEMA, "schema_version")


def token(value):
    require(isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9_.-]{1,128}", value), "identity")


def digest(value):
    require(isinstance(value, str) and re.fullmatch(r"[0-9a-f]{64}", value), "sha256")


def ns(value):
    require(type(value) is int and 0 <= value <= MAX_NS, "timestamp")


def number(value, lower, upper, reason):
    require(type(value) in (int, float) and lower <= value <= upper, reason)


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def sha256(data):
    return hashlib.sha256(data).hexdigest()


def unique_keys(pairs):
    result = {}
    for key, value in pairs:
        require(key not in result, "duplicate_key")
        result[key] = value
    return result


def reject_nonfinite(_value):
    raise Invalid("nonfinite_number")


def read_json(data):
    return json.loads(data, object_pairs_hook=unique_keys, parse_constant=reject_nonfinite)


def check_policy(policy):
    envelope(policy, "clock_id world_frame sensor_frames path_digests model_sha256 config_sha256 "
                     "max_issue_age_ns max_observation_age_ns max_issue_input_age_ns")
    obj(policy["sensor_frames"], "RGB LWIR")
    obj(policy["path_digests"], "RGB LWIR")
    for value in (policy["clock_id"], policy["world_frame"], *policy["sensor_frames"].values()):
        token(value)
    for value in (policy["model_sha256"], policy["config_sha256"], *policy["path_digests"].values()):
        digest(value)
    for field in ("max_issue_age_ns", "max_observation_age_ns", "max_issue_input_age_ns"):
        ns(policy[field])
    require(policy["max_issue_age_ns"] >= HORIZON_NS, "policy_horizon")


def check_observation(obs, policy):
    obj(obs, "id realization_id clock_id modality frame_id start_ns end_ns available_ns payload_sha256")
    token(obs["id"])
    token(obs["realization_id"])
    digest(obs["payload_sha256"])
    require(obs["clock_id"] == policy["clock_id"], "observation_clock")
    token(obs["modality"])
    frames = policy["sensor_frames"]
    require(obs["modality"] in frames and obs["frame_id"] == frames[obs["modality"]], "sensor_frame")
    for field in ("start_ns", "end_ns", "available_ns"):
        ns(obs[field])
    require(obs["start_ns"] <= obs["end_ns"] <= obs["available_ns"], "exposure_order")


def check_decision(decision, policy):
    envelope(decision, "clock_id decision_ns candidate_id observation path association issue arrival")
    require(decision["clock_id"] == policy["clock_id"], "decision_clock")
    token(decision["candidate_id"])
    decision_time = decision["decision_ns"]
    ns(decision_time)
    obs = decision["observation"]
    check_observation(obs, policy)
    require(obs["available_ns"] <= decision_time, "current_observation_after_decision")

    if decision["arrival"] is not None:
        arrival = obj(decision["arrival"], "received_ns forecast_sha256")
        ns(arrival["received_ns"])
        digest(arrival["forecast_sha256"])
    if decision["path"] is None or decision["association"] is None:
        require(decision["path"] is None and decision["association"] is None, "partial_association")
        return None

    path = obj(decision["path"], "id modality world_frame transform_sha256 origin_m end_m")
    token(path["id"])
    digest(path["transform_sha256"])
    require(path["world_frame"] == policy["world_frame"], "world_frame")
    require(path["modality"] == obs["modality"], "path_modality")
    points = (path["origin_m"], path["end_m"])
    for point in points:
        require(isinstance(point, list) and len(point) == 3, "path_coordinates")
        for coordinate in point:
            number(coordinate, -sys.float_info.max, sys.float_info.max, "path_coordinates")
    require(math.isclose(math.dist(*points), 10, rel_tol=0, abs_tol=1e-9), "path_length")
    path_hash = sha256(encode(path))
    require(path_hash == policy["path_digests"][obs["modality"]], "unqualified_path")

    association = obj(decision["association"], "candidate_id observation_sha256 path_sha256 "
                                               "registered_ns bound_ns evidence_sha256")
    digest(association["evidence_sha256"])
    for field in ("registered_ns", "bound_ns"):
        ns(association[field])
    require(association["candidate_id"] == decision["candidate_id"] and
            association["observation_sha256"] == sha256(encode(obs)) and
            association["path_sha256"] == path_hash, "candidate_association")
    require(obs["available_ns"] <= association["bound_ns"] <= decision_time and
            association["registered_ns"] <= association["bound_ns"], "association_order")

    return path_hash


def check_issue(issue, obs, policy):
    obj(issue, "id time_ns inputs")
    token(issue["id"])
    issue_time = issue["time_ns"]
    ns(issue_time)
    require(issue_time < obs["start_ns"], "issue_not_before_target_exposure")
    inputs = issue["inputs"]
    require(isinstance(inputs, list) and len(inputs) == len(BAND_NM), "issue_inputs")
    for record in inputs:
        obj(record, "observation path_sha256 bound_ns association_sha256")
        source = record["observation"]
        check_observation(source, policy)
        require(record["path_sha256"] == policy["path_digests"][source["modality"]], "issue_path")
        digest(record["association_sha256"])
        ns(record["bound_ns"])
        require(source["realization_id"] == obs["realization_id"], "issue_realization")
        require(source["available_ns"] <= issue_time, "future_issue_input")
        require(source["available_ns"] <= record["bound_ns"] <= issue_time, "issue_association_order")
        require(issue_time - source["end_ns"] <= policy["max_issue_input_age_ns"], "old_issue_input")
        require(source["id"] != obs["id"], "candidate_used_as_issue_input")
    require({record["observation"]["modality"] for record in inputs} == BAND_NM.keys() and
            len({record["observation"]["id"] for record in inputs}) == len(inputs), "duplicate_issue_input")
    return [sha256(encode(record)) for record in inputs]


def check_distribution(forecast):
    status = forecast["status"]
    require(status in ("conditioned", "prior_only", "prior_fallback", "abstain"), "forecast_status")
    flags = forecast["source_flags"]
    require(isinstance(flags, list), "source_flags")
    for flag in flags:
        token(flag)
    if status != "conditioned":
        require(forecast["distribution"] is None and forecast["ess"] is None, "unavailable_payload")
        return
    distribution = obj(forecast["distribution"], "quantity unit band_nm representation scope samples")
    require((distribution["quantity"], distribution["unit"], distribution["representation"],
             distribution["scope"]) == ("direct_transmission", "1", "empirical_equal_weight", SCOPE),
            "uncertainty_semantics")
    require(distribution["band_nm"] == BAND_NM[forecast["modality"]], "spectral_band")
    samples = distribution["samples"]
    require(isinstance(samples, list) and len(samples) == SAMPLES, "sample_count")
    for sample in samples:
        number(sample, 0, 1, "transmission_range")
    number(forecast["ess"], MIN_ESS, BANK_SIZE, "conditioning_ess")


def check_forecast(forecast, decision, policy, path_hash, input_hashes):
    envelope(forecast, "clock_id realization_id modality path_sha256 issue_id issue_ns emitted_ns "
                       "horizon_ns target_ns model_sha256 config_sha256 input_sha256 method "
                       "source_row_sha256 source_flags status distribution ess")
    obs = decision["observation"]
    require(forecast["clock_id"] == policy["clock_id"], "forecast_clock")
    require(forecast["realization_id"] == obs["realization_id"], "forecast_realization")
    require(forecast["modality"] == obs["modality"], "forecast_modality")
    require(forecast["path_sha256"] == path_hash, "forecast_path")
    require(forecast["model_sha256"] == policy["model_sha256"] and
            forecast["config_sha256"] == policy["config_sha256"] and
            forecast["method"] == "joint", "forecast_producer")
    digest(forecast["source_row_sha256"])
    for field in ("issue_ns", "emitted_ns", "horizon_ns", "target_ns"):
        ns(forecast[field])
    issue = decision["issue"]
    require(issue is not None, "missing_issue_receipt")
    require(decision["association"]["registered_ns"] <= issue["time_ns"], "path_registered_after_issue")
    require(forecast["issue_id"] == issue["id"] and forecast["issue_ns"] == issue["time_ns"],
            "forecast_origin")
    require(forecast["input_sha256"] == input_hashes, "forecast_inputs")
    require(forecast["horizon_ns"] == HORIZON_NS and
            forecast["issue_ns"] + forecast["horizon_ns"] == forecast["target_ns"] == obs["end_ns"],
            "forecast_target")
    require(forecast["issue_ns"] <= forecast["emitted_ns"] <= obs["start_ns"], "forecast_emission")
    check_distribution(forecast)


def evaluate(policy, decision, forecast_bytes):
    """Use trusted policy and receipts to validate one candidate and optional payload."""
    check_policy(policy)
    path_hash = check_decision(decision, policy)
    arrival = decision["arrival"]
    obs = decision["observation"]
    issue = decision["issue"]
    input_hashes = None if issue is None else check_issue(issue, obs, policy)
    if forecast_bytes is None:
        require(arrival is None, "missing_payload_for_receipt")
        reason = "missing_candidate_path" if path_hash is None else "missing_forecast"
        return "UNAVAILABLE", reason
    require(path_hash is not None, "forecast_without_candidate_path")
    forecast = read_json(forecast_bytes)
    check_forecast(forecast, decision, policy, path_hash, input_hashes)
    if arrival is None:
        return "UNAVAILABLE", "arrival_unwitnessed"
    require(arrival["forecast_sha256"] == sha256(forecast_bytes), "forecast_digest")
    received = arrival["received_ns"]
    require(forecast["emitted_ns"] <= received, "arrival_before_emission")
    now = decision["decision_ns"]
    if received > now:
        return "UNAVAILABLE", "arrival_after_decision"
    if received >= obs["start_ns"]:
        return "UNAVAILABLE", "arrival_not_before_target_exposure"
    if now - forecast["issue_ns"] > policy["max_issue_age_ns"]:
        return "UNAVAILABLE", "stale_forecast"
    if now - obs["end_ns"] > policy["max_observation_age_ns"]:
        return "UNAVAILABLE", "stale_observation"
    if forecast["status"] != "conditioned":
        return "UNAVAILABLE", forecast["status"]
    if forecast["source_flags"]:
        return "UNAVAILABLE", "flagged_joint_conditioning"
    return "ADMITTED", "causal_context"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("policy", type=Path)
    parser.add_argument("decision", type=Path)
    parser.add_argument("forecast", type=Path, nargs="?")
    args = parser.parse_args()
    try:
        forecast = args.forecast.read_bytes() if args.forecast is not None else None
        status, reason = evaluate(read_json(args.policy.read_bytes()),
                                  read_json(args.decision.read_bytes()), forecast)
    except Invalid as error:
        status, reason = "REJECTED", str(error)
    except (ValueError, OSError, RecursionError):
        status, reason = "REJECTED", "unreadable_input"
    admitted = status == "ADMITTED"
    print(encode({
        "status": status,
        "reason": reason,
        "context": "eligible" if admitted else "current_evidence_only",
        "forecast_sha256": sha256(forecast) if admitted else None,
    }).decode())
    return 2 if status == "REJECTED" else 0


if __name__ == "__main__":
    raise SystemExit(main())
