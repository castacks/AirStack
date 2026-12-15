"""Independent numerical and seeded ensemble checks for T80."""

from copy import deepcopy
import importlib.util
from pathlib import Path
import unittest

import numpy as np

from candidates import candidates
from model import Gaussian, Observation, SpectralOU

ROOT = Path(__file__).resolve().parents[2]
POINT = Observation(3)
RAY = Observation(2, "integral", 10, -1)
AVERAGE = Observation(17, "average", 8)
GEOMETRY = (POINT, RAY, AVERAGE)
ARMS = candidates()


def run_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Verification(unittest.TestCase):
    def test_frozen_recovery(self):
        frozen = run_module("environment", ROOT / "m05/environment.py")
        basis = frozen.Field(64, (0.2, 0.5, 0.3))
        model = ARMS["C00"]
        weights = np.sqrt([0.2, 0.5, 0.5, 0.3, 0.3])
        frozen_state = np.array([0.7, -0.3, 0.1, 0.9, -0.2])
        state = weights * frozen_state * [1, 0.5, -0.5, 0.5, -0.5]
        for dt in (0.042, 2, 18):
            decayed = frozen.advance(frozen_state, np.zeros(5), (frozen.transition(dt, 6, 1)[0], 0))
            expected = frozen.evaluate(decayed, basis.basis(3, dt, 1))
            self.assertAlmostEqual(model.observe(model.advance(state, dt), [POINT])[0], expected)

    def test_transition_and_invariant_spectrum(self):
        for model in ARMS.values():
            for a, b in ((0, 1e-13), (0.17, 3.12), (0.5, 100)):
                f, q = model.transition(a)
                g, r = model.transition(b)
                combined_f, combined_q = model.transition(a + b)
                phase = np.exp(-(model.rates + 1j * model.k) * b)
                np.testing.assert_allclose(g[1::2, 1::2].diagonal(), phase.real, atol=1e-14)
                np.testing.assert_allclose(g[2::2, 1::2].diagonal(), phase.imag, atol=1e-14)
                np.testing.assert_allclose(r[0], 0.2 * -np.expm1(-2 * b / 6))
                np.testing.assert_allclose(g @ f, combined_f, atol=1e-14)
                np.testing.assert_allclose(g @ np.diag(q) @ g.T + np.diag(r),
                                           np.diag(combined_q), atol=1e-14)
                prior = np.diag(model.diagonal)
                np.testing.assert_allclose(g @ prior @ g.T + np.diag(r), prior, atol=1e-14)

    def test_fourier_reconstruction_and_dc(self):
        model = ARMS["C11"]
        state = model.stationary(np.random.default_rng(3))
        coeff = model.coefficients(state)
        np.testing.assert_array_equal(coeff, coeff[::-1].conj())
        field = coeff @ np.exp(1j * np.r_[-model.k[::-1], 0, model.k] * POINT.origin_m)
        self.assertAlmostEqual(field.imag, 0)
        self.assertAlmostEqual(model.observe(state, [POINT])[0], field.real)
        np.testing.assert_allclose(model.observe(state, [Observation(7, "average", 64)]), state[0])

    def test_quadrature_and_cross_covariance(self):
        model = ARMS["C11"]
        nodes, weights = np.polynomial.legendre.leggauss(32)
        expanded = []
        for obs in GEOMETRY:
            if obs.kind == "point":
                expanded.append((np.array([obs.origin_m]), np.ones(1)))
            else:
                expanded.append((obs.origin_m + obs.direction * obs.length_m * (nodes + 1) / 2,
                                 weights / 2 * (obs.length_m if obs.kind == "integral" else 1)))
        for lag in (0, -3, 2):
            expected = []
            for x, wx in expanded:
                line = []
                for y, wy in expanded:
                    phase = (x[:, None] - y[None, :] - lag)[:, :, None] * model.k
                    kernel = 0.2 * np.exp(-abs(lag) / 6) + np.cos(phase) @ (
                        2 * np.array(model.positive_powers) * np.exp(-model.rates * abs(lag)))
                    line.append(wx @ kernel @ wy)
                expected.append(line)
            np.testing.assert_allclose(model.stationary_covariance(lag, GEOMETRY, GEOMETRY),
                                       expected, atol=3e-14)
        rows, _ = model.operator([POINT, Observation(3, "average", 1e-12),
                                  Observation(3, "integral", 0)])
        np.testing.assert_allclose(rows[0], rows[1], atol=1e-12)
        np.testing.assert_array_equal(rows[2], 0)

    def test_factor_isolation(self):
        for model in ARMS.values():
            self.assertAlmostEqual(model.point_variance, 1)
            self.assertEqual((model.latent_mean, model.zero_power, model.velocity_m_s), (0, 0.2, 1))
            np.testing.assert_allclose(model.stationary_covariance(0, [POINT], [POINT]), [[1]])
        for a, b in (("C00", "C10"), ("C01", "C11")):
            self.assertEqual(ARMS[a].positive_powers, ARMS[b].positive_powers)
            np.testing.assert_array_equal(ARMS[a].stationary_covariance(0, GEOMETRY, GEOMETRY),
                                          ARMS[b].stationary_covariance(0, GEOMETRY, GEOMETRY))
        np.testing.assert_array_equal(ARMS["C10"].rates, ARMS["C11"].rates[:2])
        np.testing.assert_array_equal(ARMS["C01"].rates, [1 / 6] * 4)
        self.assertLess(ARMS["C01"].positive_powers[0], ARMS["C00"].positive_powers[0])
        self.assertGreater(sum(ARMS["C01"].positive_powers[2:]), 0)
        self.assertNotAlmostEqual(ARMS["C00"].stationary_covariance(0, [RAY], [RAY])[0, 0],
                                  ARMS["C01"].stationary_covariance(0, [RAY], [RAY])[0, 0])
        alternative = candidates(period_m=21, ratios=(2, 3, 0, 7), sigma=2, latent_mean=-2, beta=0)
        for a, b in (("C00", "C10"), ("C01", "C11")):
            self.assertEqual(alternative[a], alternative[b])
            self.assertAlmostEqual(alternative[b].point_variance, 4)
            np.testing.assert_array_equal(alternative[b].operator([RAY])[1], [-20])

    def test_posterior_and_joint_forecast(self):
        reference = run_module("t79_spectral", ROOT / "physics-sil/tide-t79/spectral.py")
        noise = np.array([[0.06, 0.015], [0.015, 0.09]])
        data = np.array([0.4, -0.25])
        observations = (POINT, AVERAGE)
        queries = ((6, RAY), (0, POINT), (2, AVERAGE), (6, AVERAGE), (2, RAY))
        for model in ARMS.values():
            h, _ = model.operator(observations)
            posterior = model.condition(observations, data, noise)
            precision = np.diag(1 / model.diagonal) + h.T @ np.linalg.solve(noise, h)
            expected = np.linalg.inv(precision)
            np.testing.assert_allclose(posterior.covariance, expected, atol=2e-15)
            np.testing.assert_allclose(posterior.mean, expected @ h.T @ np.linalg.solve(noise, data))
            times = [0, 0] + [t for t, _ in queries]
            rows, offset = model.operator([*observations, *(obs for _, obs in queries)])
            responses = (rows[:, 1::2] - 1j * rows[:, 2::2]) / 2
            kernel = reference.stationary_covariance(
                times, responses, rows[:, 0], model.k[:, None], np.array(model.positive_powers),
                [model.velocity_m_s], rates=model.rates, zero_power=model.zero_power,
                zero_rate=model.lambda0_s_inv)
            mean, cov = reference.conditional_moments(offset, kernel, data, noise)
            result = model.forecast(queries, posterior)
            np.testing.assert_allclose(result.mean, mean, atol=3e-14)
            np.testing.assert_allclose(result.covariance, cov, atol=3e-14)
            np.testing.assert_array_equal(result.covariance, result.covariance.T)
            self.assertGreaterEqual(np.linalg.eigvalsh(result.covariance)[0], -1e-13)
            np.testing.assert_allclose(result.intervals().mean(axis=1), result.mean)

    def test_ensemble_and_rng_restoration(self):
        # Fixed seed and 60,000 trajectories. Standardized tolerances cover
        # sampling error while retaining sensitivity to incorrect OU scaling.
        count = 60_000
        for model in ARMS.values():
            rng = np.random.default_rng(8080)
            transition, innovation = model.transition(0.7)
            first = model.stationary(rng, count=count)
            snapshot = deepcopy(rng.bit_generator.state)
            second = model.advance(first, 0.7, rng)
            rng.bit_generator.state = snapshot
            np.testing.assert_array_equal(second, model.advance(first, 0.7, rng))
            residual = (second - first @ transition.T) / np.sqrt(innovation)
            np.testing.assert_allclose(residual.mean(axis=0), 0, atol=0.022)
            np.testing.assert_allclose(np.cov(residual, rowvar=False), np.eye(model.size), atol=0.03)
            np.testing.assert_allclose(np.cov(second / np.sqrt(model.diagonal), rowvar=False),
                                       np.eye(model.size), atol=0.03)
            posterior = model.condition([POINT], [0.4], [[0.06]])
            paths = rng.multivariate_normal(posterior.mean, posterior.covariance, count)
            queries = ((0, POINT), (0.7, RAY), (3.2, AVERAGE), (3.2, RAY))
            prediction = model.forecast(queries, posterior)
            out = []
            last = 0
            for time, obs in queries:
                paths = model.advance(paths, time - last, rng)
                rows, offset = model.operator([obs])
                out.append((paths @ rows.T + offset)[:, 0])
                last = time
            standard = (np.array(out).T - prediction.mean) / np.sqrt(prediction.covariance.diagonal())
            np.testing.assert_allclose(standard.mean(axis=0), 0, atol=0.022)
            np.testing.assert_allclose(np.cov(standard, rowvar=False),
                                       prediction.covariance / np.sqrt(np.outer(
                                           prediction.covariance.diagonal(),
                                           prediction.covariance.diagonal())), atol=0.03)

    def test_invalid_inputs_and_degenerate_support(self):
        model = ARMS["C11"]
        for bad in (-1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                model.transition(bad)
        with self.assertRaises(ValueError):
            SpectralOU(64, 1, 0, 1, 0, ())
        with self.assertRaises(ValueError):
            candidates(beta=-1)
        with self.assertRaises(ValueError):
            candidates(ratios=(1, 1, 0))
        with self.assertRaises(ValueError):
            Observation(0, "average", 0)
        for noise in ([[0, 1], [1, 0]], [[1, 1], [0, 1]], [[1, 0], [0, np.nan]]):
            with self.assertRaises(ValueError):
                model.condition([POINT, RAY], [1, 2], noise)
        with self.assertRaises(ValueError):
            model.condition([POINT, POINT], [1, 1], np.zeros((2, 2)))
        with self.assertRaises(ValueError):
            model.forecast([(1, POINT)], Gaussian(np.zeros(model.size), -np.eye(model.size)))
        dc = SpectralOU(64, 1, 1 / 6, 0, 0.2, ())
        np.testing.assert_allclose(dc.forecast([(2, RAY)]).covariance, [[20]])
        np.testing.assert_allclose(model.condition([], [], np.empty((0, 0))).covariance,
                                   model.prior().covariance)


if __name__ == "__main__":
    unittest.main()
