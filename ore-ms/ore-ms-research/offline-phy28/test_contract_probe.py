"""Offline PHY-28 verification using the frozen M08 predictor and analytic issues."""

import json
import math
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

from contract_probe import (ALIGNMENT_NS, ARMS, HORIZON_NS, SYNTHETIC_ENDPOINT, SYNTHETIC_PATH,
                            Exposure, Forecast, Reference, Slot, empirical_crps, evaluate, issue_row,
                            paired_intervals, seal)


RESEARCH = Path(__file__).resolve().parents[1]
ANALYTIC = RESEARCH / "offline-geometry-m08"
sys.path.insert(0, str(ANALYTIC))
from adapter import contract, dynamics, forecast, issue_rows, label_rows, load_fixture, write_rows
from scores import crps


def analytic_issues():
    fixture, length, inverse = load_fixture(ANALYTIC / "fixture.json")
    codes = [row[3:] for row in issue_rows(fixture["issues"], length, inverse)]
    for entry, values in zip(fixture["issues"], codes, strict=True):
        epoch = (entry["tick"] + 1) * fixture["tick_period_ns"]
        slot = Slot(entry["realization"], "synthetic", epoch, epoch + HORIZON_NS,
                    "fixture-clock", SYNTHETIC_PATH, SYNTHETIC_ENDPOINT)
        rgb = Exposure(slot.clock, slot.path, epoch - 1, epoch, epoch, tuple(values[:3]))
        lwir = replace(rgb, codes=tuple(values[3:]))
        yield slot, rgb, lwir


class NumericalInterfaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.issues = tuple(analytic_issues())
        cls.rows = tuple(issue_row(slot, (rgb,), (lwir,)) for slot, rgb, lwir in cls.issues)

    def launch_m08(self, folder, issue_path):
        forecast_path = folder / "forecasts.csv"
        python = [sys.executable, "-B", str(RESEARCH / "m08/predict.py")]
        subprocess.run([*python, str(issue_path), str(forecast_path)], cwd=folder,
                       capture_output=True, text=True, check=True)
        return forecast_path

    def test_three_arms_share_frozen_bank_and_rgb_mask(self):
        for row in self.rows:
            issue = dict(zip(contract.FEATURES, map(str, row), strict=True))
            with self.subTest(episode=issue["realization"]):
                results = {arm: {h: (status, flags, ess, draws)
                                 for h, status, flags, ess, draws in forecast(issue, arm)}
                           for arm in ARMS}
                self.assertTrue(all(results[arm][2][0] == "conditioned" for arm in ARMS))
                self.assertEqual(results["persistence"][2], results["joint"][0])
                self.assertNotEqual(results["joint"][0][3], results["joint"][2][3])
                self.assertNotEqual(results["RGB"][2][3], results["joint"][2][3])
                masked = issue | {"lwir_code": ""}
                masked_rgb = list(forecast(masked, "RGB"))
                self.assertEqual(list(forecast(issue, "RGB")), masked_rgb)
                self.assertEqual(list(forecast(issue | {"lwir_code": "4095"}, "RGB")), masked_rgb)
                for unmasked, joint in zip(masked_rgb, forecast(masked, "joint"), strict=True):
                    self.assertEqual(unmasked[:2], joint[:2])
                    self.assertEqual(unmasked[3:], joint[3:])
                    self.assertEqual(joint[2], "lwir_code_missing")

    def test_one_target_horizon_and_independent_crps(self):
        fixture, length, _ = load_fixture(ANALYTIC / "fixture.json")
        start = fixture["future_seed_base"]
        seeds = range(start, start + len(fixture["issues"]))
        labels = {episode: t550 for _, episode, _, horizon, _, t550, _ in
                  label_rows(fixture, length, seeds) if horizon == 2}
        with TemporaryDirectory() as work:
            folder = Path(work)
            issue_path = folder / "issues.csv"
            write_rows(issue_path, contract.FEATURES, self.rows)
            output = self.launch_m08(folder, issue_path)
            parsed = [row for row in contract.rows(output, contract.FORECASTS)
                      if row["method"] in ARMS and row["horizon_s"] == "2"]
            self.assertCountEqual([(row["realization"], row["method"]) for row in parsed],
                                  [(slot.episode, arm) for slot, _, _ in self.issues for arm in ARMS])
            # A separate optical-depth calculation supplies the common dimensionless T550 label.
            for row in parsed:
                draws = sorted(dynamics.targets(burden)[1] for burden in json.loads(row["burden_samples"]))
                label = labels[row["realization"]]
                self.assertEqual(len(draws), 128)
                self.assertTrue(all(0 <= value <= 1 for value in draws))
                self.assertAlmostEqual(empirical_crps(tuple(draws), label), crps(draws, label), places=14)
        self.assertEqual(empirical_crps((0., 1.), .5), .25)

    def test_evaluation_sidecars_do_not_change_issued_or_replayed_bytes(self):
        sidecars = {
            "reference.json": ({"future_T550": .35}, {"future_T550": .9}),
            "future_rgb.json": ({"rgb": [11, 12, 13]}, {"rgb": [1, 2, 3]}),
            "future_lwir.json": ({"lwir": 14}, {"lwir": 4}),
            "controller.json": ({"seed": 1, "schedule": [0, 1]}, {"seed": 7, "schedule": [1, 0]}),
            "holdout_metadata.json": ({"session": "test-1", "regime": "A"},
                                      {"session": "test-2", "regime": "B"}),
            "scorer_calibration.json": ({"label_offset": .01, "scale": 1}, {"label_offset": .02, "scale": 2}),
        }
        with TemporaryDirectory() as work:
            folder = Path(work)
            issue_path = folder / "issues.csv"
            write_rows(issue_path, contract.FEATURES, self.rows)
            for name, (original, _) in sidecars.items():
                (folder / name).write_text(json.dumps(original))
            output = self.launch_m08(folder, issue_path)
            locked = folder / "locked_forecasts.csv"
            locked.write_bytes(output.read_bytes())
            expected = locked.read_bytes()
            for name, (original, changed) in sidecars.items():
                with self.subTest(sidecar=name):
                    path = folder / name
                    old = path.read_bytes()
                    path.write_text(json.dumps(changed))
                    self.assertNotEqual(path.read_bytes(), old)
                    self.assertEqual(self.launch_m08(folder, issue_path).read_bytes(), expected)
                    self.assertEqual(locked.read_bytes(), expected)
                    path.write_text(json.dumps(original))

    def test_strict_csv_schema_and_policy_metadata(self):
        issue = dict(zip(contract.FEATURES, map(str, self.rows[0]), strict=True))
        relabeled = issue | {"realization": "renamed", "split": "development"}
        self.assertEqual(list(forecast(issue, "joint")), list(forecast(relabeled, "joint")))
        self.assertEqual(list(forecast(issue | {"case": "range_unknown"}, "joint"))[0][1], "abstain")
        with TemporaryDirectory() as work:
            folder = Path(work)
            issue_path = folder / "issues.csv"
            write_rows(issue_path, (*contract.FEATURES, "future_reference"), [(*self.rows[0], .35)])
            with self.assertRaises(subprocess.CalledProcessError) as raised:
                self.launch_m08(folder, issue_path)
            self.assertIn("unexpected input columns", raised.exception.stderr)

    def test_frozen_status_cannot_define_native_joint_count(self):
        issue = dict(zip(contract.FEATURES, map(str, self.rows[0]), strict=True))
        partial = {h: (status, flags, draws) for h, status, flags, _, draws
                   in forecast(issue | {"lwir_code": ""}, "joint")}
        self.assertEqual(partial[2][:2], ("conditioned", "lwir_code_missing"))
        self.assertEqual(len(json.loads(partial[2][2])), 128)
        missing = dict.fromkeys(contract.FEATURES[3:], "")
        prior = {h: (status, draws) for h, status, _, _, draws in forecast(issue | missing, "joint")}
        self.assertEqual(prior[2][0], "prior_fallback")
        self.assertEqual(len(json.loads(prior[2][1])), 128)

    def test_issue_alignment_and_cutoff(self):
        slot, rgb, lwir = self.issues[0]
        self.assertEqual(issue_row(slot, (rgb,), (lwir,)), self.rows[0])
        edge = replace(lwir, midpoint_ns=rgb.midpoint_ns - ALIGNMENT_NS)
        self.assertEqual(issue_row(slot, (rgb,), (edge,)), self.rows[0])
        for candidate in (replace(edge, midpoint_ns=edge.midpoint_ns - 1),
                          replace(lwir, available_ns=slot.issue_ns + 1),
                          replace(lwir, end_ns=slot.issue_ns + 1, available_ns=slot.issue_ns + 1),
                          replace(lwir, midpoint_ns=slot.issue_ns + 1),
                          replace(lwir, clock="different"), replace(lwir, path="different"),
                          replace(lwir, midpoint_ns=float(lwir.midpoint_ns))):
            with self.subTest(exposure=candidate), self.assertRaises(ValueError):
                issue_row(slot, (rgb,), (candidate,))
        for invalid in ((), (rgb, rgb)):
            with self.subTest(exposures=invalid), self.assertRaises(ValueError):
                issue_row(slot, invalid, (lwir,))
        with self.assertRaisesRegex(ValueError, "two-second"):
            issue_row(replace(slot, target_ns=slot.target_ns + 1), (rgb,), (lwir,))
        with self.assertRaisesRegex(ValueError, "unsupported path or endpoint"):
            issue_row(replace(slot, endpoint="physical-band-transmission"), (rgb,), (lwir,))


def evaluation_fixture():
    slots = [Slot(f"episode-{i:02}", f"session-{i // 8}", i * 3 * HORIZON_NS,
                  i * 3 * HORIZON_NS + HORIZON_NS, "fixture-clock", SYNTHETIC_PATH, SYNTHETIC_ENDPOINT)
             for i in range(24)]
    forecasts = [Forecast(slot, arm, (value,), "issued", native_joint=True if arm == "joint" else None)
                 for slot in slots for arm, value in zip(ARMS, (.5, .75, .875), strict=True)]
    labels = [Reference(slot, slot.target_ns, .49, .50, .51, .01) for slot in slots]
    return slots, forecasts, labels


class EvaluationTests(unittest.TestCase):
    def setUp(self):
        self.slots, self.forecasts, self.labels = evaluation_fixture()

    def evaluate(self, forecast_seal=None, reference_seal=None):
        # Fixed development-only point mass in this fixture. Never fitted to the labels.
        forecasts_digest = seal(self.forecasts) if forecast_seal is None else forecast_seal
        labels_digest = seal(self.labels) if reference_seal is None else reference_seal
        return evaluate(self.slots, self.forecasts, self.labels, forecasts_digest, labels_digest, (.375,))

    def test_paired_crps_target_response_and_sensitivity(self):
        result = self.evaluate()
        self.assertEqual(result["verdict"], "PASS")
        self.assertEqual(result["mean_crps"], (0., .25, .375))
        self.assertEqual(result["paired_intervals"], ((.25, .25), (.375, .375)))
        self.assertEqual(result["sensitivity"]["low"], (.25, .375))
        self.assertTrue(math.isclose(result["sensitivity"]["high"][0], .23))
        self.assertTrue(math.isclose(result["sensitivity"]["high"][1], .355))
        self.assertEqual(len(result["session_gains"]), 3)
        locked = seal(self.forecasts)
        self.labels[0] = replace(self.labels[0], low=.80, nominal=.81, high=.82)
        self.assertNotEqual(self.evaluate(forecast_seal=locked)["mean_crps"], result["mean_crps"])
        self.assertEqual(seal(self.forecasts), locked)

    def test_bootstrap_keeps_pairs_and_session_sizes(self):
        # Session constants make an incorrectly pooled bootstrap produce wider intervals.
        sessions = [[(.125, .25)] * 8, [(.25, .50)] * 8, [(.375, .75)] * 8]
        self.assertEqual(paired_intervals(sessions), ((.25, .25), (.50, .50)))
        sessions[0][0] = (.5, 1.)
        first, second = paired_intervals(sessions)
        self.assertGreater(first[1], first[0])
        self.assertEqual(second, tuple(2 * value for value in first))
        self.assertEqual(paired_intervals(sessions), (first, second))

    def test_qualified_negative_and_each_score_gate(self):
        for joint, rgb, persistence, low, nominal, high, gate in (
                (.25, .765625, .875, .49, .5, .51, "10%"),
                (.49, .513, .875, .48, .5, .52, "sensitivity"),
                (.25, .75, .75, .49, .5, .51, "zero gain")):
            with self.subTest(gate=gate):
                values = dict(zip(ARMS, (joint, rgb, persistence), strict=True))
                self.forecasts = [replace(item, draws=(values[item.arm],)) for item in self.forecasts]
                self.labels = [replace(label, low=low, nominal=nominal, high=high,
                                       expanded_uncertainty=.02) for label in self.labels]
                result = self.evaluate()
                self.assertEqual(result["verdict"], "FAIL")
                if gate == "10%":
                    self.assertTrue(0 < result["relative_gain"][0] < .10)
                    self.assertGreater(result["paired_intervals"][0][0], 0)
                if gate == "sensitivity":
                    self.assertTrue(all(gain >= .10 for gain in result["relative_gain"]))
                    self.assertGreater(result["paired_intervals"][0][0], 0)
                    self.assertLess(result["sensitivity"]["high"][0], 0)
        values = {"joint": .21875, "RGB": .8125, "persistence": .875}
        self.forecasts = [replace(item, draws=(values[item.arm],)) for item in self.forecasts]
        at_boundary = self.evaluate()
        self.assertEqual(at_boundary["relative_gain"][0], .10)
        self.assertEqual(at_boundary["verdict"], "PASS")

    def test_positive_point_gain_with_interval_crossing_zero_fails(self):
        self.forecasts = [replace(item, draws=(.45 if int(item.slot.episode[-2:]) % 2 else .11,))
                          if item.arm == "joint" else item for item in self.forecasts]
        result = self.evaluate()
        self.assertTrue(all(gain >= .10 for gain in result["relative_gain"]))
        self.assertTrue(all(gain > 0 for values in result["sensitivity"].values() for gain in values))
        low, high = result["paired_intervals"][0]
        self.assertLess(low, 0)
        self.assertGreater(high, 0)
        self.assertEqual(result["verdict"], "FAIL")

    def test_native_count_and_scored_fallback(self):
        for index in (0, 3):
            self.forecasts[index] = replace(self.forecasts[index], draws=(), status="unavailable",
                                            reason="fixture guard", native_joint=False)
        result = self.evaluate()
        self.assertEqual(result["verdict"], "PASS")
        self.assertEqual(result["native_joint"], 22)
        self.assertEqual(result["unavailable"], {"joint": 2})
        self.assertEqual(result["mean_crps"][0], 2 * .125 / 24)
        self.forecasts[6] = replace(self.forecasts[0], slot=self.forecasts[6].slot)
        self.assertEqual(self.evaluate()["verdict"], "FAIL")
        self.assertEqual(self.evaluate()["native_joint"], 21)
        self.forecasts[6] = replace(self.forecasts[6], native_joint=None)
        self.assertIn("native joint disposition", self.evaluate()["reason"])

    def test_reference_alignment_boundaries_and_invalid_labels(self):
        label = self.labels[0]
        for signed in (-ALIGNMENT_NS, ALIGNMENT_NS):
            self.labels[0] = replace(label, observed_ns=label.slot.target_ns + signed)
            self.assertEqual(self.evaluate()["verdict"], "PASS")
        for invalid in (replace(label, observed_ns=label.slot.target_ns + ALIGNMENT_NS + 1),
                        replace(label, slot=replace(label.slot, target_ns=label.slot.target_ns + 1)),
                        replace(label, slot=replace(label.slot, session="wrong")),
                        replace(label, slot=replace(label.slot, clock="wrong")),
                        replace(label, slot=replace(label.slot, endpoint="burden")),
                        replace(label, qualified=False), replace(label, expanded_uncertainty=.02001)):
            with self.subTest(label=invalid):
                self.labels[0] = invalid
                self.assertIn("reference", self.evaluate()["reason"])
        self.labels[0] = label
        self.labels.append(label)
        self.assertIn("duplicate", self.evaluate()["reason"])
        del self.labels[-2:]
        self.assertEqual(self.evaluate()["verdict"], "INCONCLUSIVE")

    def test_invalid_provenance_or_incomplete_roster_is_inconclusive(self):
        self.assertIn("seal", self.evaluate(forecast_seal="invalid")["reason"])
        self.assertIn("seal", self.evaluate(forecast_seal="")["reason"])
        old_seal = seal(self.labels)
        self.labels[0] = replace(self.labels[0], high=.52)
        self.assertIn("seal", self.evaluate(reference_seal=old_seal)["reason"])
        self.forecasts[0] = replace(self.forecasts[0], slot=replace(self.forecasts[0].slot, path="wrong"))
        self.assertIn("forecast association", self.evaluate()["reason"])
        self.forecasts.pop(0)
        self.assertIn("arm record", self.evaluate()["reason"])
        self.slots.pop()
        self.assertIn("session schedule", self.evaluate()["reason"])


if __name__ == "__main__":
    unittest.main()
