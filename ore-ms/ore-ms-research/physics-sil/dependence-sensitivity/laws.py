"""Experimental stochastic laws. Frozen operational modules remain read-only."""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parents[1]
LOCK = json.loads((HERE / "protocol.json").read_text())
CONFIG = json.loads((SOURCE / "m08/config.json").read_text())
OPTICS = json.loads((SOURCE / "m07/config.json").read_text())["optical"]
ARMS = tuple(LOCK["laws"])
TIME = np.array(CONFIG["horizons_s"])
RAY = (np.arange(CONFIG["segments"]) + 0.5) * CONFIG["length_m"] / CONFIG["segments"]
PROBES = np.array(LOCK["probe_xyz_time"])
THRESHOLDS = np.array([LOCK["burden_upper_event"], CONFIG["rgb_event_below"],
                       CONFIG["lwir_event_below"]])


def basis(x):
    angle = 2 * np.pi * np.remainder(x, CONFIG["period_m"]) / CONFIG["period_m"]
    pieces = [np.full_like(angle, np.sqrt(CONFIG["weights"][0]))]
    for harmonic, weight in enumerate(CONFIG["weights"][1:], 1):
        pieces.extend([np.sqrt(weight) * np.cos(harmonic * angle),
                       np.sqrt(weight) * np.sin(harmonic * angle)])
    return np.column_stack(pieces)


def rotation(x, y, spatial=True):
    law = LOCK["laws"]["spatial"]
    upstream = -np.expm1(-np.maximum(-x, 0) / law["upstream_length_m"])
    crosswind = np.tanh(y / law["crosswind_length_m"])
    return float(spatial) * law["rotation_rad"] * (upstream + crosswind)


def logistic(x):
    if not np.isfinite(x).all():
        raise ValueError("nonfinite latent field")
    return np.exp(-np.logaddexp(0, -x))


def ou(dt, tau):
    if not np.isfinite([dt, tau]).all() or min(dt, tau) <= 0:
        raise ValueError("invalid OU step")
    return np.exp(-dt / tau), np.sqrt(-np.expm1(-2 * dt / tau))


def update(values, noise, dt, tau):
    decay, scale = ou(dt, tau)
    return decay * values + scale * noise


def issue_burden(coefficients):
    return logistic(coefficients @ basis(RAY).T).mean(axis=1)


def project(seed, initial, *, spatial=True, switching=True, multiscale=True):
    """One CRN roster. Axes are law, row, horizon (or probe)."""
    rng = np.random.Generator(np.random.PCG64(seed))
    n, k = initial.shape
    auxiliary = rng.standard_normal((n, k))
    p = LOCK["laws"]["multiscale"]
    fast, slow = p["fast_tau_s"], p["slow_tau_s"]
    nominal = LOCK["laws"]["frozen"]["tau_s"]
    if not multiscale:
        fast = slow = nominal
    w, v = np.sqrt(p["fast_variance_fraction"]), np.sqrt(1 - p["fast_variance_fraction"])
    first, second = initial, auxiliary
    carrier = initial
    sign = np.ones(n)
    fast_state, slow_state = w * first + v * second, v * first - w * second
    burden = np.empty((len(ARMS), n, len(TIME)))
    latent_mean = np.empty_like(burden)
    probes = np.empty((len(ARMS), n, len(PROBES)))
    innovations = []
    for j, horizon in enumerate(TIME):
        if j:
            dt = horizon - TIME[j - 1]
            z, extra = rng.standard_normal((2, n, k))
            uniforms = rng.random(n)
            innovations.append(z[:, 0])
            first = update(first, z, dt, nominal)
            second = update(second, extra, dt, nominal)
            switch = LOCK["laws"]["switching"]
            carrier = update(carrier, z, dt, switch["carrier_tau_s"] if switching else nominal)
            if switching:
                odd = -0.5 * np.expm1(-2 * switch["flip_rate_s_inv"] * dt)
                sign *= np.where(uniforms < odd, -1.0, 1.0)
            fast_state = update(fast_state, w * z + v * extra, dt, fast)
            slow_state = update(slow_state, v * z - w * extra, dt, slow)

        probe_rows = np.flatnonzero(PROBES[:, 2] == horizon)
        x = np.r_[RAY, PROBES[probe_rows, 0]] - CONFIG["velocity_m_s"] * horizon
        y = np.r_[np.zeros(len(RAY)), PROBES[probe_rows, 1]]
        features = basis(x).T
        angle = rotation(x, y, spatial)
        base = first @ features
        fields = [base, base * np.cos(angle) + (second @ features) * np.sin(angle),
                  (carrier * sign[:, None]) @ features, (w * fast_state + v * slow_state) @ features]
        if j == 0 and any(not np.allclose(item[:, :len(RAY)], base[:, :len(RAY)],
                                         atol=LOCK["tolerances"]["algebra"], rtol=0) for item in fields):
            raise ValueError("inconsistent issue field")
        for a, field in enumerate(fields):
            ray = field[:, :len(RAY)] if j else base[:, :len(RAY)]
            burden[a, :, j] = logistic(ray).mean(axis=1)
            latent_mean[a, :, j] = ray.mean(axis=1)
            probes[a][:, probe_rows] = field[:, len(RAY):]
    return burden, latent_mean, probes, np.array(innovations)


def covariance(points, arm):
    x, y, t = np.asarray(points).T
    x = x - CONFIG["velocity_m_s"] * t
    lag = np.abs(t[:, None] - t)
    spatial = basis(x) @ basis(x).T
    nominal = LOCK["laws"]["frozen"]["tau_s"]
    if arm == "multiscale":
        p = LOCK["laws"][arm]
        weight = p["fast_variance_fraction"]
        temporal = weight * np.exp(-lag / p["fast_tau_s"])
        temporal += (1 - weight) * np.exp(-lag / p["slow_tau_s"])
    else:
        temporal = np.exp(-lag / nominal)
    if arm == "spatial":
        angle = rotation(x, y)
        spatial *= np.cos(angle[:, None] - angle)
    if arm == "switching":
        p = LOCK["laws"][arm]
        rate = 1 / p["carrier_tau_s"] + 2 * p["flip_rate_s_inv"]
        if not np.isclose(rate, 1 / nominal, atol=1e-15, rtol=0):
            raise ValueError("switching covariance match violated")
    return spatial * temporal


def projections(burden):
    length = CONFIG["length_m"]
    rgb = np.exp(-length * (OPTICS["rgb_floor"] + OPTICS["rgb_span"] * burden))
    lwir = np.exp(-length * (OPTICS["lwir_floor"][1] + OPTICS["lwir_span"][1] * burden))
    return np.stack([burden, rgb, lwir], axis=-1)


def events(values):
    result = values < THRESHOLDS
    result[..., 0] = values[..., 0] > THRESHOLDS[0]
    return result
