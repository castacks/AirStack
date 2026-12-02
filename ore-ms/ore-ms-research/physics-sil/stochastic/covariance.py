"""Gaussian reference at declared point/time coordinates, without subject kernels."""
import math
from statistics import NormalDist

import numpy as np
from scipy.integrate import quad
from scipy.linalg import expm


def spatial_kernel(offset_m, period_m, weights):
    phase = 2 * math.pi * offset_m / period_m
    return math.fsum(weight * math.cos(mode * phase) for mode, weight in enumerate(weights))


def joint_covariance(points, period_m, weights, velocity, tau, sigma):
    rows = []
    for _, t, x in points:
        row = []
        for _, s, y in points:
            lag = s - t
            offset = y - x - velocity * lag
            row.append(sigma**2 * math.exp(-abs(lag) / tau) * spatial_kernel(offset, period_m, weights))
        rows.append(row)
    return np.array(rows)


def draw(covariance, cases, seed):
    factor = np.linalg.cholesky(covariance)
    rng = np.random.Generator(np.random.PCG64DXSM(seed))
    return rng.standard_normal((cases, len(factor))) @ factor.T


def transition_reference(step, tau, sigma):
    decay = expm(np.array([[-step / tau]]))[0, 0]
    variance, quadrature_error = quad(
        lambda s: (2 * sigma**2 / tau) * math.exp(-2 * s / tau),
        0, step, epsabs=1e-14, epsrel=1e-14,
    )
    return float(decay), variance, quadrature_error


def standard_covariance(field, plan, *, velocity=None, tau=None):
    return joint_covariance(
        plan["points"], field["period_m"], field["weights"],
        field["velocity_m_s"] if velocity is None else velocity,
        field["burden_tau"] if tau is None else tau, field["burden_sigma"],
    )


def endpoint_scores(values, plan, rho, width_factor=1):
    columns = dict(zip((point[0] for point in plan["points"]), values.T, strict=True))
    issue = columns.pop("start")
    future = columns["comove_6"]
    innovation = (future - rho * issue) / math.sqrt(1 - rho**2)
    half_width = NormalDist().inv_cdf((1 + plan["conditional_interval_coverage"]) / 2)
    return {
        "issue_mean": issue,
        "issue_second_moment": issue**2,
        "future_second_moment": future**2,
        **{f"cdf_{threshold}": issue <= threshold for threshold in plan["cdf_thresholds"]},
        **{name: issue * endpoint for name, endpoint in columns.items()},
        "innovation_mean": innovation,
        "innovation_second_moment": innovation**2,
        "issue_innovation_cross": issue * innovation,
        "coverage": abs(innovation) <= width_factor * half_width,
    }


def expected_endpoints(plan, covariance):
    return {
        "issue_mean": 0.0,
        "issue_second_moment": 1.0,
        "future_second_moment": 1.0,
        **{f"cdf_{threshold}": NormalDist().cdf(threshold) for threshold in plan["cdf_thresholds"]},
        **{point[0]: float(covariance[0, index]) for index, point in enumerate(plan["points"]) if index},
        "innovation_mean": 0.0,
        "innovation_second_moment": 1.0,
        "issue_innovation_cross": 0.0,
        "coverage": plan["conditional_interval_coverage"],
    }
