"""Run the frozen M08 forecast policy with a T80 latent bank."""

from functools import lru_cache
from pathlib import Path
import random
import sys
from types import FunctionType

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
# Frozen modules use sibling top-level imports when invoked as scripts.
sys.path.insert(0, str(ROOT / "m08"))
sys.path.insert(0, str(ROOT / "physics-sil/tide-t80"))

import contract
import dynamics
import predict
from candidates import M05_WEIGHTS, candidates
from environment import logistic
from model import Observation


def candidate(name, tau=None):
    config = dynamics.CONFIG
    if tuple(config["weights"]) != M05_WEIGHTS:
        raise ValueError("frozen spectrum differs from T80 C00")
    if name not in ("C00", "C10", "C01", "C11"):
        raise ValueError("unknown candidate")
    return candidates(period_m=config["period_m"], velocity_m_s=config["velocity_m_s"],
                      tau_s=config["tau_s"] if tau is None else tau,
                      sigma=config["sigma"])[name]


def frozen_state(model, coefficients, time_s):
    """Map frozen co-moving coefficients to an instantaneous fixed-frame state."""
    coefficients = np.asarray(coefficients, dtype=float)
    config = dynamics.CONFIG
    if (model.size != dynamics.MODEL.size or coefficients.shape != (model.size,)
            or not np.isfinite(coefficients).all() or not np.isfinite(time_s)
            or model.period_m != config["period_m"] or model.velocity_m_s != config["velocity_m_s"]
            or model.latent_mean != 0 or model.zero_power != config["sigma"]**2 * M05_WEIGHTS[0]
            or model.positive_powers != tuple(config["sigma"]**2 * w / 2 for w in M05_WEIGHTS[1:])):
        raise ValueError("mapping requires the frozen M05 basis and finite state/time")
    scales = np.sqrt(M05_WEIGHTS)
    phase = np.exp(-1j * model.k * model.velocity_m_s * time_s)
    positive = scales[1:] * (coefficients[1::2] - 1j * coefficients[2::2]) * phase / 2
    result = np.empty_like(coefficients)
    result[0], result[1::2], result[2::2] = scales[0] * coefficients[0], positive.real, positive.imag
    return result


@lru_cache(maxsize=32)
def midpoint_rows(model, length_m):
    if not np.isfinite(length_m) or length_m <= 0:
        raise ValueError("expected a finite positive path length in metres")
    count = dynamics.CONFIG["segments"]
    return model.operator(Observation((i + 0.5) * length_m / count) for i in range(count))


def burden(model, state, length_m=dynamics.LENGTH):
    """Apply frozen logistic at each fixed midpoint, then average."""
    rows, offsets = midpoint_rows(model, length_m)
    state = np.asarray(state, dtype=float)
    if state.ndim not in (1, 2) or state.shape[-1] != model.size or not np.isfinite(state).all():
        raise ValueError("invalid spectral state")
    latent = np.atleast_2d(state) @ rows.T + offsets
    values = np.array([sum(map(logistic, row)) / len(row) for row in latent])
    return float(values[0]) if state.ndim == 1 else values


def bank_orders(paths):
    return tuple(sorted(range(len(paths)), key=lambda i: paths[i][j])
                 for j in range(len(dynamics.HORIZONS)))


def path_bank(name, *, count, seed, coupled=False, tau=None, innovation_sigma=None):
    """Build coherent burden paths. Coupling replays the reference RNG draws."""
    model = candidate(name, tau)
    if not isinstance(count, int) or count <= 0 or (coupled and name != "C00"):
        raise ValueError("invalid bank size or coupled candidate")
    sigma = dynamics.CONFIG["sigma"] if innovation_sigma is None else innovation_sigma
    if not np.isfinite(sigma) or sigma < 0:
        raise ValueError("invalid innovation scale")
    noise_ratio = sigma / dynamics.CONFIG["sigma"]
    horizons = dynamics.HORIZONS
    scales = np.sqrt(np.repeat(M05_WEIGHTS, [1, 2, 2])) * np.array([1, .5, -.5, .5, -.5])
    if coupled:
        rng = random.Random(seed)
        draws = np.array([rng.gauss(0, 1) for _ in range(count * len(horizons) * model.size)])
        draws = draws.reshape(count, len(horizons), model.size)
        state = draws[:, 0] * scales * dynamics.CONFIG["sigma"]
    else:
        rng = np.random.default_rng(seed)
        state = model.stationary(rng, count=count)
    paths = [burden(model, state)]
    for j, (previous, time) in enumerate(zip(horizons, horizons[1:]), 1):
        transition, innovation = model.transition(time - previous)
        if coupled:
            # The reference draws co-moving quadratures. Rotate their innovations
            # at the destination timestamp to compare on a common random stream.
            angle = -model.k * model.velocity_m_s * time
            noise = (draws[:, j, 1::2] - 1j * draws[:, j, 2::2]) * np.exp(1j * angle)
            standardized = np.empty_like(state)
            standardized[:, 0] = draws[:, j, 0]
            standardized[:, 1::2], standardized[:, 2::2] = noise.real, noise.imag
        else:
            standardized = rng.standard_normal(state.shape)
        state = state @ transition.T + standardized * np.sqrt(innovation) * noise_ratio
        paths.append(burden(model, state))
    return np.column_stack(paths)


def forecast_adapter(name, *, seed=None, count=None, coupled=False):
    """Return the M08 issue-row forecast with a private candidate bank binding.

    The frozen function supplies all guards, likelihoods, fallback logic and
    serialized marginal semantics. Its module globals are left untouched.
    """
    candidate(name)
    if seed is None:
        seed = dynamics.CONFIG["bank_seed"]
    if count is None:
        count = dynamics.CONFIG["bank_size"]

    @lru_cache(maxsize=3)
    def bank(tau, sigma):
        paths = path_bank(name, count=count, seed=seed, coupled=coupled, tau=tau,
                          innovation_sigma=sigma)
        return paths, bank_orders(paths)

    return FunctionType(predict.forecast.__code__, dict(vars(predict), bank=bank),
                        predict.forecast.__name__)
