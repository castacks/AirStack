"""Authored receipts and black-box tests for the isolated command-line validator."""

import hashlib
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

VALIDATOR = Path(__file__).with_name("contract.py")
SCHEMA = "m11-sil-t08.v1"
MS = 1_000_000
ISSUE = 1_000 * MS
TARGET = 3_000 * MS


def serialized(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":")).encode("utf-8")


def checksum(data):
    return hashlib.sha256(data).hexdigest()


def key(label):
    return checksum(label.encode("ascii"))


def observation(identifier, modality, end, delivery):
    return {
        "id": identifier, "realization_id": "run17", "clock_id": "clock.epoch8",
        "modality": modality, "frame_id": f"{modality}.optical",
        "start_ns": end - MS, "end_ns": end, "available_ns": delivery,
        "payload_sha256": key(identifier),
    }


def fixture(modality="RGB"):
    obs = observation("decision-frame", modality, TARGET, TARGET + MS)
    paths = {
        sensor: {
            "id": f"fixed-{sensor}", "modality": sensor, "world_frame": "receiver-local",
            "transform_sha256": key(f"{sensor}-extrinsics"),
            "origin_m": [0, 0, 0], "end_m": [10, 0, 0],
        }
        for sensor in ("RGB", "LWIR")
    }
    path_digests = {sensor: checksum(serialized(path)) for sensor, path in paths.items()}
    issue_inputs = [
        {"observation": observation("issue-rgb", "RGB", ISSUE - 4 * MS, ISSUE - MS),
         "path_sha256": path_digests["RGB"], "bound_ns": ISSUE,
         "association_sha256": key("issue-rgb-association")},
        {"observation": observation("issue-lwir", "LWIR", ISSUE - 3 * MS, ISSUE - 2 * MS),
         "path_sha256": path_digests["LWIR"], "bound_ns": ISSUE,
         "association_sha256": key("issue-lwir-association")},
    ]
    policy = {
        "schema": SCHEMA, "clock_id": "clock.epoch8", "world_frame": "receiver-local",
        "sensor_frames": {"RGB": "RGB.optical", "LWIR": "LWIR.optical"},
        "path_digests": path_digests, "model_sha256": key("fixture-model"),
        "config_sha256": key("fixture-config"), "max_issue_age_ns": 2_100 * MS,
        "max_observation_age_ns": 20 * MS, "max_issue_input_age_ns": 20 * MS,
    }
    forecast = {
        "schema": SCHEMA, "clock_id": "clock.epoch8", "realization_id": "run17",
        "modality": modality, "path_sha256": path_digests[modality],
        "issue_id": "issue-1", "issue_ns": ISSUE, "emitted_ns": ISSUE + 30 * MS,
        "horizon_ns": 2_000 * MS, "target_ns": TARGET, "method": "joint",
        "model_sha256": policy["model_sha256"], "config_sha256": policy["config_sha256"],
        "input_sha256": [checksum(serialized(source)) for source in issue_inputs],
        "source_row_sha256": key("fixture-source-row"), "source_flags": [],
        "status": "conditioned", "ess": 32.5,
        "distribution": {
            "quantity": "direct_transmission", "unit": "1",
            "band_nm": 550 if modality == "RGB" else 11000,
            "representation": "empirical_equal_weight",
            "scope": "conditional_state_process_fixed_parameters",
            "samples": [index / 128 for index in range(1, 129)],
        },
    }
    decision = {
        "schema": SCHEMA, "clock_id": "clock.epoch8", "decision_ns": TARGET + 10 * MS,
        "candidate_id": "candidate-4", "observation": obs, "path": paths[modality],
        "association": {
            "candidate_id": "candidate-4", "observation_sha256": checksum(serialized(obs)),
            "path_sha256": path_digests[modality], "registered_ns": ISSUE - 40 * MS,
            "bound_ns": TARGET + 5 * MS, "evidence_sha256": key("fixture-association"),
        },
        "issue": {"id": "issue-1", "time_ns": ISSUE, "inputs": issue_inputs},
        "arrival": {"received_ns": ISSUE + 50 * MS, "forecast_sha256": checksum(serialized(forecast))},
    }
    return policy, decision, forecast


class ContractTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.workdir = Path(directory.name)

    def run_case(self, policy, decision, forecast, *, reseal=True, hash_seed="1"):
        # Give semantic controls matching byte receipts so digest rejection cannot mask them.
        payload = serialized(forecast) if isinstance(forecast, dict) else forecast
        if reseal and payload is not None and decision["arrival"] is not None:
            decision["arrival"]["forecast_sha256"] = checksum(payload)
        filenames = [self.workdir / name for name in ("policy.json", "decision.json")]
        for filename, value in zip(filenames, (policy, decision), strict=True):
            filename.write_bytes(serialized(value))
        if payload is not None:
            filenames.append(self.workdir / "forecast.json")
            filenames[-1].write_bytes(payload)
        return subprocess.run(
            [sys.executable, str(VALIDATOR), *map(str, filenames)], cwd=self.workdir,
            env=os.environ | {"PYTHONHASHSEED": hash_seed}, capture_output=True, check=False,
        )

    def expect(self, status, reason, *args, **kwargs):
        process = self.run_case(*args, **kwargs)
        self.assertEqual(process.stderr, b"")
        self.assertEqual(process.returncode, 2 if status == "REJECTED" else 0)
        context = "eligible" if status == "ADMITTED" else "current_evidence_only"
        digest = checksum((self.workdir / "forecast.json").read_bytes()) if status == "ADMITTED" else None
        self.assertEqual(process.stdout, serialized({
            "status": status, "reason": reason, "context": context, "forecast_sha256": digest,
        }) + b"\n")
        return process.stdout

    def test_both_spectral_marginals_are_admitted(self):
        for modality in ("RGB", "LWIR"):
            with self.subTest(modality=modality):
                self.expect("ADMITTED", "causal_context", *fixture(modality), reseal=False)

    def test_inclusive_decision_and_freshness_boundaries(self):
        policy, decision, forecast = fixture()
        decision["association"]["bound_ns"] = decision["decision_ns"]
        policy["max_issue_age_ns"] = decision["decision_ns"] - ISSUE
        policy["max_observation_age_ns"] = decision["decision_ns"] - TARGET
        policy["max_issue_input_age_ns"] = 4 * MS
        forecast["ess"] = 24
        forecast["distribution"]["samples"][0] = 0
        self.expect("ADMITTED", "causal_context", policy, decision, forecast)

    def test_absent_unwitnessed_and_late_payloads(self):
        policy, decision, forecast = fixture()
        self.expect("REJECTED", "missing_payload_for_receipt", policy, decision, None)
        decision["arrival"] = None
        self.expect("UNAVAILABLE", "missing_forecast", policy, decision, None)
        self.expect("UNAVAILABLE", "arrival_unwitnessed", policy, decision, forecast)
        decision["issue"] = None
        self.expect("UNAVAILABLE", "missing_forecast", policy, decision, None)
        self.expect("REJECTED", "missing_issue_receipt", policy, decision, forecast)
        for received, reason in (
            (TARGET - MS, "arrival_not_before_target_exposure"),
            (TARGET + MS, "arrival_not_before_target_exposure"),
            (TARGET + 11 * MS, "arrival_after_decision"),
        ):
            with self.subTest(received=received):
                policy, decision, forecast = fixture()
                decision["arrival"]["received_ns"] = received
                self.expect("UNAVAILABLE", reason, policy, decision, forecast)

    def test_stale_payloads_and_non_conditioned_statuses(self):
        policy, decision, forecast = fixture()
        decision["decision_ns"] = ISSUE + policy["max_issue_age_ns"] + 1
        self.expect("UNAVAILABLE", "stale_forecast", policy, decision, forecast)
        decision["decision_ns"] = TARGET + policy["max_observation_age_ns"] + 1
        self.expect("UNAVAILABLE", "stale_observation", policy, decision, forecast)
        policy, decision, forecast = fixture()
        forecast["source_flags"] = ["lwir_code_missing"]
        self.expect("UNAVAILABLE", "flagged_joint_conditioning", policy, decision, forecast)
        for status in ("prior_fallback", "prior_only", "abstain"):
            with self.subTest(status=status):
                policy, decision, forecast = fixture()
                forecast["status"] = status
                self.expect("REJECTED", "unavailable_payload", policy, decision, forecast)
                forecast.update(distribution=None, ess=None)
                self.expect("UNAVAILABLE", status, policy, decision, forecast)

    def test_unqualified_path_needs_no_fabricated_association(self):
        policy, decision, forecast = fixture()
        decision["path"] = None
        self.expect("REJECTED", "partial_association", policy, decision, forecast)
        decision["association"] = None
        self.expect("REJECTED", "forecast_without_candidate_path", policy, decision, forecast)
        decision["arrival"] = None
        self.expect("UNAVAILABLE", "missing_candidate_path", policy, decision, None)

    def test_forecast_identity_and_causality(self):
        for field, value, reason in (
            ("clock_id", "clock.restarted", "forecast_clock"),
            ("realization_id", "run18", "forecast_realization"),
            ("modality", "LWIR", "forecast_modality"),
            ("path_sha256", key("other-path"), "forecast_path"),
            ("issue_id", "other-issue", "forecast_origin"),
            ("issue_ns", ISSUE + 1, "forecast_origin"),
            ("horizon_ns", 6_000 * MS, "forecast_target"),
            ("target_ns", TARGET + 1, "forecast_target"),
            ("emitted_ns", ISSUE - 1, "forecast_emission"),
            ("emitted_ns", TARGET, "forecast_emission"),
            ("input_sha256", [key("unobserved")], "forecast_inputs"),
            ("model_sha256", key("other-model"), "forecast_producer"),
            ("config_sha256", key("other-config"), "forecast_producer"),
            ("source_row_sha256", "unsealed", "sha256"),
            ("source_flags", "lwir_code_missing", "source_flags"),
            ("method", "slow_dynamics", "forecast_producer"),
            ("ess", 23.99, "conditioning_ess"),
            ("ess", 2048.01, "conditioning_ess"),
        ):
            with self.subTest(field=field, value=value):
                policy, decision, forecast = fixture()
                forecast[field] = value
                self.expect("REJECTED", reason, policy, decision, forecast)
        policy, decision, forecast = fixture()
        forecast["emitted_ns"] = decision["arrival"]["received_ns"] + 1
        self.expect("REJECTED", "arrival_before_emission", policy, decision, forecast)
        policy, decision, forecast = fixture()
        decision["arrival"]["forecast_sha256"] = key("different-payload")
        self.expect("REJECTED", "forecast_digest", policy, decision, forecast, reseal=False)

    def test_candidate_path_and_frame_witnesses(self):
        for section, field, value, reason in (
            ("association", "candidate_id", "other", "candidate_association"),
            ("association", "observation_sha256", key("other"), "candidate_association"),
            ("association", "path_sha256", key("other"), "candidate_association"),
            ("association", "registered_ns", ISSUE + 1, "path_registered_after_issue"),
            ("association", "bound_ns", TARGET, "association_order"),
            ("association", "bound_ns", TARGET + 11 * MS, "association_order"),
            ("observation", "clock_id", "clock.restarted", "observation_clock"),
            ("observation", "frame_id", "LWIR.optical", "sensor_frame"),
            ("observation", "available_ns", TARGET + 11 * MS, "current_observation_after_decision"),
            ("observation", "start_ns", TARGET + MS, "exposure_order"),
            ("path", "transform_sha256", key("other"), "unqualified_path"),
            ("path", "world_frame", "stage-z-up", "world_frame"),
            ("path", "modality", "LWIR", "path_modality"),
            ("path", "end_m", [9, 0, 0], "path_length"),
            ("path", "end_m", [0, 10, 0], "unqualified_path"),
        ):
            with self.subTest(section=section, field=field, value=value):
                policy, decision, forecast = fixture()
                decision[section][field] = value
                self.expect("REJECTED", reason, policy, decision, forecast)

    def test_issue_exposures_are_independently_bound_and_precede_issue(self):
        for field, value, reason in (
            ("available_ns", ISSUE + 1, "future_issue_input"),
            ("clock_id", "clock.restarted", "observation_clock"),
            ("realization_id", "run18", "issue_realization"),
            ("frame_id", "LWIR.optical", "sensor_frame"),
            ("id", "decision-frame", "candidate_used_as_issue_input"),
            ("id", "issue-lwir", "duplicate_issue_input"),
            ("payload_sha256", key("replacement-observation"), "forecast_inputs"),
        ):
            with self.subTest(field=field, value=value):
                policy, decision, forecast = fixture()
                decision["issue"]["inputs"][0]["observation"][field] = value
                self.expect("REJECTED", reason, policy, decision, forecast)
        for field, value, reason in (
            ("path_sha256", key("other-issue-ray"), "issue_path"),
            ("bound_ns", ISSUE + 1, "issue_association_order"),
            ("bound_ns", ISSUE - 2 * MS, "issue_association_order"),
            ("association_sha256", key("other-evidence"), "forecast_inputs"),
        ):
            with self.subTest(binding=field, value=value):
                policy, decision, forecast = fixture()
                decision["issue"]["inputs"][0][field] = value
                self.expect("REJECTED", reason, policy, decision, forecast)
        policy, decision, forecast = fixture()
        policy["max_issue_input_age_ns"] = 3 * MS
        self.expect("REJECTED", "old_issue_input", policy, decision, forecast)
        policy, decision, forecast = fixture()
        decision["issue"]["time_ns"] = decision["observation"]["start_ns"]
        self.expect("REJECTED", "issue_not_before_target_exposure", policy, decision, forecast)

    def test_uncertainty_is_transmission_samples_in_the_admitted_band(self):
        cases = (
            ("representation", "point_estimate", "uncertainty_semantics"),
            ("quantity", "candidate_probability", "uncertainty_semantics"),
            ("unit", "metre", "uncertainty_semantics"),
            ("scope", "includes_parameter_error", "uncertainty_semantics"),
            ("band_nm", 11000, "spectral_band"),
            ("samples", [0.5] * 127, "sample_count"),
            ("samples", [True] + [0.5] * 127, "transmission_range"),
            ("samples", [1.01] + [0.5] * 127, "transmission_range"),
            ("samples", [-0.01] + [0.5] * 127, "transmission_range"),
        )
        for index, (field, value, reason) in enumerate(cases):
            with self.subTest(field=field, case=index):
                policy, decision, forecast = fixture()
                forecast["distribution"][field] = value
                self.expect("REJECTED", reason, policy, decision, forecast)

    def test_nested_truth_fields_and_invalid_json_are_rejected(self):
        for location, field in (
            ("forecast", "generator_regime"), ("forecast", "future_state"),
            ("distribution", "oracle_target"), ("observation", "is_target"),
            ("issue", "truth"), ("issue_observation", "coefficients"),
        ):
            with self.subTest(location=location, field=field):
                policy, decision, forecast = fixture()
                objects = {
                    "forecast": forecast, "distribution": forecast["distribution"],
                    "observation": decision["observation"], "issue": decision["issue"],
                    "issue_observation": decision["issue"]["inputs"][0]["observation"],
                }
                objects[location][field] = "forbidden"
                self.expect("REJECTED", "schema_fields", policy, decision, forecast)
        for literal, reason in (
            (b"NaN", "nonfinite_number"), (b"Infinity", "nonfinite_number"),
            (b"1e999", "conditioning_ess"), (b"true", "conditioning_ess"),
            (b'24,"ess":25', "duplicate_key"), (b"", "unreadable_input"),
        ):
            with self.subTest(literal=literal):
                policy, decision, forecast = fixture()
                raw = serialized(forecast).replace(b'"ess":32.5', b'"ess":' + literal)
                self.expect("REJECTED", reason, policy, decision, raw)

    def test_replay_in_fresh_process_with_changed_scoring_sidecar(self):
        truth = self.workdir / "truth.json"
        truth.write_text('{"future_state":0.95,"regime":"slow"}')
        baseline = self.expect("ADMITTED", "causal_context", *fixture())
        truth.write_text('{"future_state":0.01,"regime":"nominal"}')
        self.assertEqual(baseline, self.expect("ADMITTED", "causal_context", *fixture(), hash_seed="19"))
        policy, decision, forecast = fixture()
        forecast["distribution"]["band_nm"] = 11000
        first = self.expect("REJECTED", "spectral_band", policy, decision, forecast)
        truth.unlink()
        self.assertEqual(first, self.expect(
            "REJECTED", "spectral_band", policy, decision, forecast, hash_seed="31",
        ))


if __name__ == "__main__":
    unittest.main()
