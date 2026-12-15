"""Small deterministic CPU fixtures for the T79 mathematical contracts."""

import json
from pathlib import Path
import sys
import unittest

import numpy as np
from numpy.testing import assert_allclose

from spectral import conditional_moments, ou_step, point_response, ray_response, relaxation_rates, stationary_covariance

RESEARCH = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(RESEARCH / "m05"))
from environment import Field, advance, transition

K = np.array([[0.8, -1.2], [0.0, 1.6], [2.4, 0.0]])
POWER = np.array([0.9, 0.4, 0.15])
VELOCITY = np.array([0.31, -0.23])
RATES = np.array([0.23, 0.7, 1.3])
P_ZERO, RATE_ZERO = 0.33, 0.12


def quadrature_nodes(length, order=32):
    nodes, weights = np.polynomial.legendre.leggauss(order)
    return length * (nodes + 1) / 2, length * weights / 2


def independent_transition(dt, rate, omega, power):
    """Real rotation and direct quadrature of continuous-time diffusion."""
    cosine, sine = np.cos(omega * dt), np.sin(omega * dt)
    rotation = np.exp(-rate * dt) * np.array([[cosine, sine], [-sine, cosine]])
    r, w = quadrature_nodes(dt)
    component_variance = rate * power * np.dot(w, np.exp(-2 * rate * r))
    return rotation, component_variance


def fixtures():
    """Co-moving phase varies across asynchronous measurements and queries."""
    times = np.array([0.0, 0.32, 0.75, 1.2, 2.1])
    geometry = [
        (np.array([0.2, 0.9]), None, 0),
        (np.array([1.2, -0.4]), np.array([0.6, 0.8]), 0.7),
        (np.array([-0.7, 0.3]), np.array([0.0, 1.0]), 1.4),
        (np.array([1.3, 0.1]), np.array([1.0, 0.0]), 0.9),
        (np.array([0.2, -0.8]), np.array([-0.8, 0.6]), 1.1),
    ]
    return times, geometry


def operators(k, geometry):
    weights = [1 if direction is None else length for _, direction, length in geometry]
    transfers = [point_response(k, x) if direction is None else ray_response(k, x, direction, length)
                 for x, direction, length in geometry]
    return np.array(transfers), np.array(weights)


def integration_nodes(geometry):
    origin, direction, length = geometry
    if direction is None:
        return origin[None, :], np.ones(1)
    coordinates, weights = quadrature_nodes(length)
    return origin + coordinates[:, None] * direction, weights


class DynamicsTests(unittest.TestCase):
    def test_rate_units_and_nested_candidates(self):
        scale_x, scale_t = 80.0, 0.125
        baseline, cm, epsilon, kappa = 0.2, 0.7, 0.014, 0.0024
        r0 = relaxation_rates(K, baseline)
        r1 = relaxation_rates(K, baseline, cm, epsilon)
        r2 = relaxation_rates(K, baseline, cm, epsilon, kappa)
        assert_allclose(r0, baseline)
        assert_allclose(r1 - r0, cm * epsilon**(1/3) * np.linalg.norm(K, axis=1)**(2/3))
        assert_allclose(r2 - r1, kappa * np.sum(K**2, axis=1))
        assert_allclose(relaxation_rates(
            K / scale_x, baseline / scale_t, cm, epsilon * scale_x**2 / scale_t**3,
            kappa * scale_x**2 / scale_t), r2 / scale_t)
        assert_allclose(K / scale_x @ (VELOCITY * scale_x / scale_t), (K @ VELOCITY) / scale_t)
        assert_allclose(0.4 * scale_x / scale_t * np.linalg.norm(K / scale_x, axis=1),
                        0.4 * np.linalg.norm(K, axis=1) / scale_t)
        with self.assertRaises(ValueError):
            relaxation_rates(K, -1)

    def test_exact_transition_with_complex_noise_normalization(self):
        dt = 0.63
        a, q = ou_step(dt, RATES, K @ VELOCITY, POWER)
        old = np.array([0.38, -0.65])
        for j, omega in enumerate(K @ VELOCITY):
            rotation, coordinate_var = independent_transition(dt, RATES[j], omega, POWER[j])
            new = a[j] * complex(*old)
            assert_allclose([new.real, new.imag], rotation @ old)
            assert_allclose(q[j] / 2, coordinate_var)

    def test_stationarity_semigroup_and_zero_step(self):
        omega = K @ VELOCITY
        a, q = ou_step(0.3, RATES, omega, POWER)
        b, v = ou_step(0.7, RATES, omega, POWER)
        total, total_q = ou_step(1.0, RATES, omega, POWER)
        assert_allclose(b * a, total)
        assert_allclose(abs(b)**2 * q + v, total_q)
        assert_allclose(abs(a)**2 * POWER + q, POWER)
        assert_allclose(ou_step(0, RATES, omega, POWER), [np.ones(3), np.zeros(3)])
        _, infinitesimal = ou_step(1e-15, RATES, omega, POWER)
        assert_allclose(infinitesimal, 2e-15 * RATES * POWER, atol=0, rtol=2e-14)
        assert_allclose(ou_step(1e3, RATES, omega, POWER), [np.zeros(3), POWER], atol=1e-40)

    def test_exact_fourier_convolution_and_scalar_variance_budget(self):
        count = 16
        x, y = np.meshgrid(np.arange(count) * (2 * np.pi / count),
                           np.arange(count) * (2 * np.pi / count), indexing="ij")
        theta = np.cos(x) + np.sin(2 * y) + 0.3 * np.cos(x + y)
        velocity = np.array([np.sin(y), np.sin(x)])
        grad_theta = np.array([-np.sin(x), 2 * np.cos(2 * y)]) - 0.3 * np.sin(x + y)
        transform = lambda field: np.fft.fft2(field, axes=(-2, -1)) / count**2
        a, u = transform(theta), transform(velocity)
        indices = np.fft.fftfreq(count) * count
        transfer = np.zeros_like(a)
        for j, l in zip(*np.nonzero(np.linalg.norm(u, axis=0) > 1e-12), strict=True):
            shifted = np.roll(a, (j, l), axis=(0, 1))
            # Incompressibility replaces (k-p) dot u_p by k dot u_p.
            assert_allclose(indices[j] * u[0, j, l] + indices[l] * u[1, j, l], 0, atol=1e-14)
            transfer -= 1j * shifted * (indices[:, None] * u[0, j, l] + indices[None, :] * u[1, j, l])
        gradient = np.array([0.2, -0.7])
        uniform = np.array([0.1, 0.3])
        kappa = 0.0024
        production = -np.einsum("i,ijk->jk", gradient, u)
        k2 = indices[:, None]**2 + indices[None, :]**2
        phase = indices[:, None] * uniform[0] + indices[None, :] * uniform[1]
        derivative = transfer + production - (1j * phase + kappa * k2) * a
        laplacian = -np.cos(x) - 4 * np.sin(2 * y) - 0.6 * np.cos(x + y)
        expected = -np.sum((uniform[:, None, None] + velocity) * grad_theta, axis=0)
        expected += kappa * laplacian - np.einsum("i,ijk->jk", gradient, velocity)
        assert_allclose(derivative, transform(expected), atol=1e-13)
        assert_allclose(np.vdot(a, transfer).real, 0, atol=1e-13)
        assert_allclose(derivative[0, 0], 0, atol=1e-13)
        assert_allclose(np.vdot(a, derivative).real, np.mean(theta * expected), atol=1e-13)

    def test_frozen_m05_covariance_and_nonzero_mean_transition(self):
        cfg = json.loads((RESEARCH / "m08/config.json").read_text())
        domain, speed, sigma, tau = (cfg[key] for key in ("period_m", "velocity_m_s", "sigma", "tau_s"))
        weights = np.array(cfg["weights"])
        field = Field(domain, tuple(weights))
        k = (2 * np.pi / domain) * np.arange(1, len(weights))[:, None]
        x = np.array([0.0, 7.0, 31.0, -8.0])
        t = np.array([0.0, 0.43, 21.0, 7.1])
        basis = np.array([field.basis(pos, time, speed) for pos, time in zip(x, t, strict=True)])
        expected = (sigma**2 * (basis @ basis.T)) * np.exp(-abs(t[:, None] - t) / tau)
        responses = np.array([point_response(k, [pos]) for pos in x])
        actual = stationary_covariance(t, responses, np.ones(len(t)), k,
                                       sigma**2 * weights[1:] / 2, [speed],
                                       rates=1/tau, zero_power=sigma**2 * weights[0], zero_rate=1/tau)
        assert_allclose(actual, expected, atol=2e-15)
        old, center = (0.4, -0.9, 1.2, -0.4, 0.03), field.mean_coefficients(0.8, cosine=0.13)
        dt = 0.43
        expected_next = advance(old, center, transition(dt, tau, 0))
        expected_field = sum(a * b for a, b in zip(expected_next, field.basis(7, dt, speed), strict=True))
        coeff = lambda real: np.sqrt(weights[1:]) * (np.array(real[1::2]) - 1j*np.array(real[2::2])) / 2
        a, _ = ou_step(dt, 1/tau, k[:, 0]*speed, 0)
        phase = np.exp(-1j*k[:, 0]*speed*dt)
        z = phase * coeff(center) + a * (coeff(old) - coeff(center))
        dc = np.sqrt(weights[0]) * (center[0] + np.exp(-dt/tau)*(old[0]-center[0]))
        assert_allclose(dc + 2*np.real(point_response(k, [7]) @ z), expected_field, atol=1e-15)

    def test_rs_gaussian_kernel_from_sweeping_average_and_non_markov_limit(self):
        k = np.array([[2.5, -0.7]])
        p, us, lag = 0.81, 0.42, 0.8
        positions = np.array([[0.1, 0.2], [0.9, -0.3]])
        h = np.array([point_response(k, x) for x in positions])
        covariance = stationary_covariance([0, lag], h, [1, 1], k, [p], VELOCITY, sweeping_speed=us)
        nodes, weights = np.polynomial.hermite.hermgauss(32)
        effective_phase = (positions[1] - positions[0] - VELOCITY * lag) @ k[0]
        shifts = us * np.linalg.norm(k) * np.sqrt(2) * nodes * lag
        expected = 2 * p * np.dot(weights, np.cos(effective_phase - shifts)) / np.sqrt(np.pi)
        assert_allclose(covariance[1, 0], expected)
        on_flow = np.array([point_response(k, VELOCITY * t) for t in (0, lag, 2*lag)])
        c = stationary_covariance([0, lag, 2*lag], on_flow, [1]*3, k, [p], VELOCITY, sweeping_speed=us)
        self.assertLess(c[0, 2]/c[0, 0], (c[0, 1]/c[0, 0])**2)


class RayTests(unittest.TestCase):
    def test_ray_integral_against_gauss_legendre_and_zero_projection(self):
        for direction in (np.array([1.0, 0.0]), np.array([0.6, 0.8]), np.array([0.0, -1.0])):
            for length in (0.0, 1e-9, 0.8, 4.0):
                origin = np.array([0.3, -0.6])
                nodes, weights = quadrature_nodes(length)
                expected = weights @ np.exp(1j * (origin + nodes[:, None] * direction) @ K.T)
                assert_allclose(ray_response(K, origin, direction, length), expected, rtol=1e-13, atol=3e-15)
        perpendicular = ray_response(K, [0.0, 0.0], [1.0, 0.0], 0.8)
        self.assertEqual(perpendicular[1], 0.8 + 0.0j)
        with self.assertRaises(ValueError):
            ray_response(K, [0, 0], [1, 1], 1)

    def test_covariance_by_independent_pointwise_double_integration(self):
        times, geometry = fixtures()
        h, dc = operators(K, geometry)
        analytical = stationary_covariance(times, h, dc, K, POWER, VELOCITY,
                                           rates=RATES, zero_power=P_ZERO, zero_rate=RATE_ZERO)
        expected = np.empty_like(analytical)
        for i, first in enumerate(geometry):
            x, w = integration_nodes(first)
            for j, second in enumerate(geometry):
                y, v = integration_nodes(second)
                lag = times[i] - times[j]
                separation = x[:, None, :] - y[None, :, :] - VELOCITY * lag
                kernel = 2 * (np.cos(separation @ K.T) @ (POWER * np.exp(-RATES * abs(lag))))
                kernel += P_ZERO * np.exp(-RATE_ZERO * abs(lag))
                expected[i, j] = w @ kernel @ v
        assert_allclose(analytical, expected, atol=3e-15)

    def test_real_field_and_covariance_positive_semidefinite_for_both_kernels(self):
        times, geometry = fixtures()
        modes = np.array([0.5+0.3j, -0.7+0.1j, 1.2-0.2j])
        h, dc = operators(K, geometry)
        physical = np.column_stack((h, h.conj())) @ np.concatenate((modes, modes.conj()))
        assert_allclose(physical.imag, 0, atol=5e-16)
        for method in (dict(rates=RATES), dict(sweeping_speed=0.6)):
            covariance = stationary_covariance(times, h, dc, K, POWER, VELOCITY, **method,
                                               zero_power=P_ZERO, zero_rate=RATE_ZERO)
            assert_allclose(covariance, covariance.T, atol=1e-14)
            self.assertGreaterEqual(np.linalg.eigvalsh(covariance).min(), -1e-13)
            assert_allclose(np.diag(covariance), 2*(abs(h)**2 @ POWER) + P_ZERO*dc**2)
        with self.assertRaises(ValueError):
            stationary_covariance(times, h[:, :2], dc, [K[0], -K[0]], POWER[:2], VELOCITY, rates=1)

    def test_short_ray_full_period_and_conserved_zero_mode_limits(self):
        period = 4.0
        k = 2*np.pi/period * np.array([[1.0], [2.0]])
        x = [0.23]
        short = 1e-9
        assert_allclose(ray_response(k, x, [1.0], short)/short, point_response(k, x), atol=2e-9)
        full = ray_response(k, x, [1.0], period)
        assert_allclose(full, 0, atol=2e-15)
        dc_weights = [1, period, 0, 2*period]
        h = np.stack([point_response(k, x), full, np.zeros(2), ray_response(k, x, [1.0], 2*period)])
        a = stationary_covariance([0, 2, 5, 6], h, dc_weights, k, [0.0, 0.0], [0.4],
                                  rates=1.0, zero_power=0.9, zero_rate=0.0)
        assert_allclose(a, 0.9*np.outer(dc_weights, dc_weights))
        assert_allclose(ou_step(100, 0, 0, 0.9), [1, 0])
        assert_allclose(ou_step(2, 0.4, 0, 0), [np.exp(-0.8), 0])


def independent_joint_factor(times, geometry):
    """Represent every state using independent real white coordinates."""
    dimension = 1 + 2*len(K)
    total = dimension * len(times)
    state_factor = np.zeros((dimension, total))
    state_factor[:, :dimension] = np.diag(np.sqrt(np.r_[P_ZERO, np.repeat(POWER/2, 2)]))
    rows = []
    for j, (time, operator) in enumerate(zip(times, geometry, strict=True)):
        if j:
            dt = time - times[j-1]
            nodes, weights = quadrature_nodes(dt)
            zero_q = 2*RATE_ZERO*P_ZERO*np.dot(weights, np.exp(-2*RATE_ZERO*nodes))
            matrix = np.diag(np.r_[np.exp(-RATE_ZERO * dt), np.zeros(dimension-1)])
            q = [zero_q]
            for mode, (rate, omega, power) in enumerate(zip(RATES, K @ VELOCITY, POWER, strict=True)):
                rotation, component_var = independent_transition(dt, rate, omega, power)
                i = 1 + 2*mode
                matrix[i:i+2, i:i+2] = rotation
                q.extend([component_var]*2)
            state_factor = matrix @ state_factor
            state_factor[:, j*dimension:(j+1)*dimension] = np.diag(np.sqrt(q))
        points, weights = integration_nodes(operator)
        angles = points @ K.T
        real_basis = np.stack([2*np.cos(angles), -2*np.sin(angles)], axis=-1).reshape(len(points), -1)
        measurement = weights @ np.column_stack([np.ones(len(points)), real_basis])
        rows.append(measurement @ state_factor)
    return np.asarray(rows)


class ForecastTests(unittest.TestCase):
    def test_joint_conditional_mean_covariance_by_independent_information_form(self):
        times, geometry = fixtures()
        h, dc = operators(K, geometry)
        joint = stationary_covariance(times, h, dc, K, POWER, VELOCITY, rates=RATES,
                                      zero_power=P_ZERO, zero_rate=RATE_ZERO)
        known_mean = 0.38 * dc
        y = np.array([1.7, -0.4])
        noise = np.array([[0.25, 0.033], [0.033, 0.08]])
        expected_joint_factor = independent_joint_factor(times, geometry)
        assert_allclose(joint, expected_joint_factor @ expected_joint_factor.T, atol=2e-15)
        H, G = expected_joint_factor[:2], expected_joint_factor[2:]
        precision = np.eye(H.shape[1]) + H.T @ np.linalg.solve(noise, H)
        latent_mean = np.linalg.solve(precision, H.T @ np.linalg.solve(noise, y-known_mean[:2]))
        expected_mean = known_mean[2:] + G @ latent_mean
        expected_cov = G @ np.linalg.solve(precision, G.T)
        predicted_mean, predicted_cov = conditional_moments(known_mean, joint, y, noise)
        assert_allclose(predicted_mean, expected_mean, atol=2e-15)
        assert_allclose(predicted_cov, expected_cov, atol=2e-15)
        self.assertGreater(np.linalg.eigvalsh(predicted_cov).min(), 0)

    def test_noiseless_identity_no_data_and_long_horizon_limits(self):
        joint = np.ones((2, 2))
        mean = [0.3, 0.3]
        result, uncertainty = conditional_moments(mean, joint, [2.1], [[0]])
        assert_allclose(result, [2.1])
        assert_allclose(uncertainty, [[0]])
        result, uncertainty = conditional_moments(mean, joint, [], np.empty((0, 0)))
        assert_allclose(result, mean)
        assert_allclose(uncertainty, joint)
        h = np.tile(point_response(K, [0.3, 0.6]), (2, 1))
        joint = stationary_covariance([0, 1e3], h, [1, 1], K, POWER, VELOCITY, rates=RATES,
                                      zero_power=P_ZERO, zero_rate=RATE_ZERO)
        result, uncertainty = conditional_moments(mean, joint, [2.1], [[0]])
        assert_allclose(result, mean[1:])
        assert_allclose(uncertainty, joint[1:, 1:])

    def test_one_observable_is_not_a_sufficient_state(self):
        rates = np.array([0.1, 1.0])
        known_a = np.array([1.0, 0.0])
        known_b = np.array([0.0, 1.0])
        assert_allclose(known_a.sum(), known_b.sum())
        multiplier, _ = ou_step(1.0, rates, 0, [1.0, 1.0])
        self.assertGreater((multiplier @ (known_a - known_b)).real, 0.5)


if __name__ == "__main__":
    unittest.main()
