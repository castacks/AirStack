"""Prospective T81 checks and compact numerical receipt."""

import hashlib
import json
from pathlib import Path
import platform
import random
import unittest

import numpy as np

from adapter import (bank_orders, burden, candidate, contract, dynamics, forecast_adapter,
                     frozen_state, path_bank, predict)
from environment import evaluate, logistic, physical_sample
from forward import AnalogNoise, CASES, code_observation, context
from model import Observation

PROTOCOL_PATH = Path(__file__).with_name("protocol.json")
PROTOCOL_SHA = "f9e9a50a2da7a3ef99d621ecb1810dd476244522cc4849a0d787a065669f8ae0"
P = json.loads(PROTOCOL_PATH.read_text())
TOL = P["coupled_absolute_tolerance"]
HORIZONS = dynamics.HORIZONS
CONFIG = dynamics.CONFIG
RECEIPT = {}


def issue_rows():
    spec = CASES["matched"]
    codes = code_observation(spec, context(spec), P["issue_truth_burden"],
                             AnalogNoise(P["issue_rgb_seed"]), random.Random(P["issue_lwir_seed"]))
    return {case: dict(zip(contract.FEATURES, (case, "0", "development",
                   *map(str, codes if case != "missing" else [""] * 4)), strict=True))
            for case in CONFIG["cases"]}


def summaries(paths, mass):
    paths, mass = np.asarray(paths), np.asarray(mass)
    targets = np.array([[dynamics.targets(b) for b in path] for path in paths])
    means = np.einsum("i,ihk->hk", mass, targets)
    centered = targets - means
    covariance = np.einsum("i,ihk,ijk->khj", mass, centered, centered)
    compressed = list(predict.marginals(paths, bank_orders(paths), mass, "joint"))
    projected = np.array([[dynamics.targets(b) for b in horizon] for horizon in compressed])
    quantiles = np.quantile(projected, P["quantile_probabilities"], axis=1)
    return {"mean": means, "variance": covariance.diagonal(axis1=1, axis2=2),
            "cross_horizon_covariance": covariance, "compressed_target_quantile": quantiles}


class Equivalence(unittest.TestCase):
    def discrepancy(self, boundary, name, actual, expected, tolerance=TOL):
        a, b = np.asarray(actual), np.asarray(expected)
        self.assertEqual(a.shape, b.shape)
        observed = float(np.max(np.abs(a - b)))
        RECEIPT.setdefault(boundary, {})[name] = {"max_absolute_error": observed,
                                                 "tolerance": tolerance}
        self.assertLessEqual(observed, tolerance, f"{boundary}: {name}")

    def test_01_latent_transform_and_path(self):
        self.assertEqual(hashlib.sha256(PROTOCOL_PATH.read_bytes()).hexdigest(), PROTOCOL_SHA)
        model = candidate("C00")
        coefficients = (0.9, -1.3, 0.4, 2.1, -0.6)
        positions = (-93, -0.25, 0, 4, 10, 63.9, 82)
        points = [Observation(x) for x in positions]
        errors = {key: [] for key in ("point", "spatial", "transition_mean", "transition_covariance",
                                      "logistic", "physical_sample", "path", "targets")}
        frozen_m05 = json.loads((dynamics.ROOT / "m05/config.json").read_text())
        for time in HORIZONS:
            state = frozen_state(model, coefficients, time)
            basis = np.array([dynamics.MODEL.basis(x, time, CONFIG["velocity_m_s"]) for x in positions])
            latents = [evaluate(coefficients, row) for row in basis]
            actual = model.observe(state, points)
            errors["point"].append(actual - latents)
            errors["spatial"].append(model.stationary_covariance(0, points, points)
                                     - CONFIG["sigma"]**2 * basis @ basis.T)
            errors["logistic"].append([logistic(a) - logistic(b) for a, b in zip(actual, latents)])
            for a, b in zip(actual, latents):
                args = (0.2, CONFIG["velocity_m_s"], frozen_m05["media"]["fog"], frozen_m05["temperature"])
                actual_sample, frozen_sample = physical_sample(a, *args), physical_sample(b, *args)
                for field in vars(actual_sample):
                    errors["physical_sample"].extend(np.atleast_1d(
                        np.asarray(getattr(actual_sample, field)) - getattr(frozen_sample, field)))
            for length in (1, 10, 19, 64):
                ref = dynamics.burden(coefficients, time, length)
                pred = burden(model, state, length)
                errors["path"].append(pred - ref)
                errors["targets"].append(np.subtract(dynamics.targets(pred), dynamics.targets(ref)))
            for dt in (0.125, 2, 6, 48):
                decay, scale = dynamics.transition(dt, CONFIG["tau_s"], CONFIG["sigma"])
                dest = np.array([dynamics.MODEL.basis(x, time + dt, CONFIG["velocity_m_s"])
                                 for x in positions])
                rows, _ = model.operator(points)
                _, q = model.transition(dt)
                errors["transition_mean"].append(rows @ model.advance(state, dt) - decay * dest @ coefficients)
                errors["transition_covariance"].append((rows * q) @ rows.T - scale**2 * dest @ dest.T)
        for name, values in errors.items():
            boundary = "E2" if name in ("logistic", "physical_sample") else "E4" if name in ("path", "targets") else "E1"
            self.discrepancy(boundary, name, values, np.zeros_like(values))

    def test_02_likelihood_and_coupled_forecast(self):
        rows = issue_rows()
        row = rows["matched"]
        admitted, _ = predict.observation(row, CASES["matched"], "joint")
        self.assertGreater(len(admitted), 0)
        self.assertEqual(predict.estimate(row, "joint")[0], "informed")
        predictions = np.array(predict.model("matched"))
        direct = np.zeros(predict.COUNT)
        for index, value, sigma in admitted:
            direct -= 0.5 * np.square((value - predictions[:, index]) / sigma)
        logs, reasons = predict.log_likelihood(row, "joint")
        self.assertEqual(reasons, predict.observation(row, CASES["matched"], "joint")[1])
        self.discrepancy("E3", "log_likelihood_grid", logs, direct, P["log_likelihood_absolute_tolerance"])
        self.discrepancy("E3", "relative_likelihood_grid", np.exp(logs - np.max(logs)),
                         np.exp(direct - direct.max()))
        frozen, _ = predict.bank(CONFIG["tau_s"], CONFIG["sigma"])
        frozen = np.asarray(frozen)
        adapted = path_bank("C00", seed=CONFIG["bank_seed"], count=CONFIG["bank_size"], coupled=True)
        self.discrepancy("E4", "coupled_bank_paths", adapted, frozen)
        interpolated = np.interp(adapted[:, 0], predict.GRID, direct)
        relative = np.exp(interpolated - direct.max())
        mass, ess = predict.weights(logs, frozen[:, 0])
        spectral_mass = relative / sum(relative)
        self.discrepancy("E3", "trajectory_relative_likelihood",
                         relative, np.exp(np.interp(frozen[:, 0], predict.GRID, logs) - max(logs)))
        self.discrepancy("E3", "normalized_trajectory_weights", spectral_mass, mass)
        self.discrepancy("E3", "effective_sample_size", 1 / (spectral_mass @ spectral_mass),
                         ess, P["ess_absolute_tolerance"])
        target = summaries(frozen, mass)
        for name, result in summaries(adapted, spectral_mass).items():
            self.discrepancy("E5_coupled", name, result, target[name])

        adapter = forecast_adapter("C00", coupled=True)
        keyed = row | {"realization": "99", "split": "holdout"}
        self.assertEqual(list(adapter(row, "joint")), list(adapter(keyed, "joint")))
        maximum_sample_error = maximum_ess_error = 0
        status_counts = {}
        for case, issue in rows.items():
            self.assertEqual(tuple(issue), contract.FEATURES)
            for method in CONFIG["cases"][case]["methods"]:
                reference = list(predict.forecast(issue, method))
                replacement = list(adapter(issue, method))
                self.assertEqual(tuple(h for h, *_ in replacement), HORIZONS)
                for left, right in zip(reference, replacement, strict=True):
                    self.assertEqual(left[:3], right[:3])
                    status_counts[right[1]] = status_counts.get(right[1], 0) + 1
                    if left[1] == "abstain":
                        self.assertEqual(right[3:], ("", ""))
                        continue
                    maximum_ess_error = max(maximum_ess_error, abs(left[3] - right[3]))
                    a, b = np.array(json.loads(left[4])), np.array(json.loads(right[4]))
                    self.assertEqual(a.size, predict.N)
                    self.assertTrue(np.all(np.diff(b) >= 0) and np.all((b >= 0) & (b <= 1)))
                    maximum_sample_error = max(maximum_sample_error, np.max(np.abs(a - b)))
        self.discrepancy("E6", "serialized_marginal_samples", maximum_sample_error, 0)
        self.discrepancy("E6", "serialized_ess", maximum_ess_error, 0, P["ess_absolute_tolerance"])
        RECEIPT["E6"].update(status_counts=status_counts, horizons_s=HORIZONS,
                            target_fields=contract.TARGETS, forecast_fields=contract.FORECASTS,
                            matched_codes=[row[field] for field in contract.FEATURES[3:]])

    def test_03_independent_distribution_and_analytical(self):
        count = P["independent_path_count_per_bank"]
        rng = random.Random(P["independent_frozen_seed"])
        tau, sigma = CONFIG["tau_s"], CONFIG["sigma"]
        frozen = np.array([dynamics.evolve(dynamics.stationary(rng, sigma, dynamics.MODEL.size),
                                          rng, tau, sigma) for _ in range(count)])
        adapted = path_bank("C00", count=count, seed=P["independent_spectral_seed"])
        logs, _ = predict.log_likelihood(issue_rows()["matched"], "joint")
        a, a_ess = predict.weights(logs, frozen[:, 0])
        b, b_ess = predict.weights(logs, adapted[:, 0])
        self.assertGreaterEqual(min(a_ess, b_ess), CONFIG["ess_min"])
        limits = {"mean": "weighted_mean", "variance": "weighted_variance",
                  "cross_horizon_covariance": "weighted_cross_covariance",
                  "compressed_target_quantile": "compressed_quantile"}
        for contrast, masses in (("prior", (np.full(count, 1 / count),) * 2),
                                 ("conditioned", (a, b))):
            expected, actual = summaries(frozen, masses[0]), summaries(adapted, masses[1])
            for name, value in actual.items():
                self.discrepancy("E5_independent", f"{contrast}_{name}", value, expected[name],
                                 P[f"independent_{limits[name]}_absolute_tolerance"])
        RECEIPT["E5_independent"]["ess"] = [a_ess, b_ess]

        model = candidate("C00")
        geometry = Observation(0, "average", dynamics.LENGTH)
        forecast = model.forecast([(h, geometry) for h in HORIZONS])
        # Independent exact frozen second moments using Gauss-Legendre integration.
        nodes, weights = np.polynomial.legendre.leggauss(32)
        rows = np.array([weights @ np.array([dynamics.MODEL.basis(
            (x + 1) * dynamics.LENGTH / 2, h, CONFIG["velocity_m_s"]) for x in nodes]) / 2
            for h in HORIZONS])
        time = np.array(HORIZONS)
        expected = sigma**2 * (rows @ rows.T) * np.exp(-abs(time[:, None] - time) / tau)
        self.discrepancy("analytical", "latent_covariance", forecast.covariance, expected)
        rng = np.random.default_rng(P["independent_spectral_seed"])
        state = model.stationary(rng, count=count)
        response, _ = model.operator([geometry])
        samples = []
        last = 0
        for h in HORIZONS:
            state = model.advance(state, h - last, rng)
            samples.append((state @ response.T)[:, 0])
            last = h
        scale = np.sqrt(forecast.covariance.diagonal())
        normalized = np.array(samples) / scale[:, None]
        self.discrepancy("analytical", "standardized_ensemble_mean", normalized.mean(axis=1),
                         forecast.mean, P["analytical_ensemble_standardized_mean_tolerance"])
        self.discrepancy("analytical", "standardized_ensemble_covariance", np.cov(normalized),
                         expected / np.outer(scale, scale),
                         P["analytical_ensemble_standardized_covariance_tolerance"])
        example = frozen_state(model, (-1, 3, -2, -1, 2), 0)
        midpoint_burden = burden(model, example)
        latent_average = model.observe(example, [geometry])[0]
        latent_midpoints = model.observe(example, [
            Observation((i + .5) * dynamics.LENGTH / CONFIG["segments"]) for i in range(CONFIG["segments"])])
        logistic_of_midpoint_mean = logistic(float(latent_midpoints.mean()))
        self.assertGreater(abs(midpoint_burden - logistic_of_midpoint_mean), 1e-4)
        RECEIPT["analytical"].update(example_nonlinear_midpoint_burden=midpoint_burden,
                                     example_logistic_of_latent_midpoint_mean=logistic_of_midpoint_mean,
                                     example_logistic_of_exact_latent_average=logistic(latent_average))

    def test_04_smoke_and_isolation(self):
        matched = issue_rows()["matched"]
        logs, _ = predict.log_likelihood(matched, "joint")
        results = {}
        for name in ("C10", "C01", "C11"):
            model = candidate(name)
            options = dict(count=P["smoke_path_count"], seed=P["smoke_seed"])
            paths = path_bank(name, **options)
            np.testing.assert_array_equal(paths, path_bank(name, **options))
            self.assertTrue(np.all(np.isfinite(paths)) and np.all((paths > 0) & (paths < 1)))
            mass, ess = predict.weights(logs, paths[:, 0])
            self.assertTrue(np.all(np.isfinite(mass)) and np.all(np.array(mass) >= 0))
            self.assertAlmostEqual(sum(mass), 1, places=13)
            self.assertAlmostEqual(model.point_variance, CONFIG["sigma"]**2)
            forecast = list(forecast_adapter(name, **options)(matched, "joint"))
            self.assertEqual(tuple(h for h, *_ in forecast), HORIZONS)
            self.assertTrue(all(status == "conditioned" for _, status, *_ in forecast))
            targets = np.array([dynamics.targets(value) for value in paths.ravel()])
            self.assertTrue(np.all((targets > 0) & (targets < 1)))
            results[name] = {"ess": ess, "point_variance": model.point_variance,
                             "latent_mean": model.latent_mean, "zero_power": model.zero_power,
                             "positive_powers": model.positive_powers, "beta": model.beta,
                             "burden_min": float(paths.min()), "burden_max": float(paths.max()),
                             "status": forecast[0][1]}
        self.assertEqual(candidate("C00").positive_powers, candidate("C10").positive_powers)
        self.assertEqual(candidate("C01").positive_powers, candidate("C11").positive_powers)
        self.assertEqual(candidate("C10").beta, candidate("C11").beta)
        self.assertEqual(candidate("C01").beta, 0)
        RECEIPT["smoke"] = results

    def test_05_invalid_inputs(self):
        with self.assertRaises(ValueError):
            candidate("unknown")
        with self.assertRaises(ValueError):
            path_bank("C11", count=5, seed=1, coupled=True)
        with self.assertRaises(ValueError):
            path_bank("C00", count=0, seed=1)
        with self.assertRaises(ValueError):
            burden(candidate("C00"), [0] * 5, 0)
        with self.assertRaises(ValueError):
            burden(candidate("C00"), [float("nan")] * 5)
        with self.assertRaises(ValueError):
            frozen_state(candidate("C01"), [0] * 9, 0)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--receipt", type=Path)
    args = parser.parse_args()
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Equivalence))
    if not result.wasSuccessful():
        raise SystemExit(1)
    if args.receipt:
        args.receipt.write_text(json.dumps({"protocol_sha256": PROTOCOL_SHA, "python": platform.python_version(),
                                           "numpy": np.__version__, "tests_passed": result.testsRun, **RECEIPT},
                                          indent=2, allow_nan=False) + "\n")
