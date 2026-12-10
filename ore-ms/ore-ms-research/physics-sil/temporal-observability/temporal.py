"""Gaussian coefficient conditioning and prospectively bound temporal support."""
from dataclasses import dataclass
from itertools import product
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
T62 = HERE.parent / "forecast-observability"
T61 = HERE.parent / "dependence-sensitivity"
sys.path.insert(0, str(T62))
from operators import (C, choose, generator, logsum, normal_logpdf, root,
                       validate_roster)  # frozen T62 helpers

P = json.loads((HERE / "protocol.json").read_text())
L = json.loads((T61 / "protocol.json").read_text())["laws"]
LAWS = P["laws"]
H = P["horizons_s"]
MID = (np.arange(C["segments"]) + 0.5) * C["length_m"] / C["segments"]
TAU = L["frozen"]["tau_s"]
LOG2PI = np.log(2 * np.pi)
PROPOSALS = P["proposal_counts"]


@dataclass(frozen=True)
class Schedule:
    times: np.ndarray
    position: np.ndarray
    pattern: np.ndarray
    speeds: tuple
    jitter: float
    noise: float
    velocity_sd: float | None


def schedule(name, *, readings=True):
    spec = P["scenarios"][name]
    spec = P["scenarios"].get(spec.get("base"), {}) | spec
    keep = spec.get("keep", np.arange(len(P["times_s"]))) if readings else []
    times = np.asarray(spec.get("times", P["times_s"]))[keep]
    pattern = np.asarray(P["nominal_clock_offsets_multipliers"])[keep]
    position = np.column_stack([P["anchor_m"] + times * spec["map"], np.zeros(len(times))])
    known = spec.get("known", False)
    speeds = (P["known_speed_m_s"],) if known else tuple(P["uncertain_speed_m_s"])
    jitter = spec.get("jitter", 0 if known or not readings else P["clock_halfwidth_s"])
    vel = None if known or not spec.get("velocity", True) else spec.get("velocity_sd", P["velocity_sd_m_s"])
    if (np.any(times + jitter >= 0) or np.any(np.diff(times) <= 2 * jitter)
            or jitter < 0 or spec.get("noise", P["scalar_sd"]) <= 0):
        raise ValueError("invalid ordering, noise or pre-issue support")
    return Schedule(times, position, pattern, speeds, jitter, spec.get("noise", P["scalar_sd"]), vel)


def check_packet(name, xyz, time, frame, clock, readings):
    plan = schedule(name)
    if frame != P["frame"] or clock != P["clock"]:
        raise ValueError("unrecognized reference frame or issue clock epoch")
    if np.any(np.asarray(time) >= 0) or np.any(np.diff(time) <= 0):
        raise ValueError("exposures must be ordered and before issue")
    if not np.array_equal(xyz, plan.position) or not np.array_equal(time, plan.times):
        raise ValueError("geometry, flow map or nominal time mismatch")
    expected = len(plan.times) + (plan.velocity_sd is not None)
    if readings.ndim != 2 or readings.shape[1] != expected or not np.isfinite(readings).all():
        raise ValueError("reading or velocity support mismatch")


def parameters(law, override=None):
    if law == "frozen":
        return (TAU if override is None else override[0],), np.ones(1), 0
    if law == "switching":
        rate = L[law]["flip_rate_s_inv"] if override is None else override[0]
        return (1 / (1 / TAU - 2 * rate),), np.ones(1), rate
    p = L[law]
    fast, slow, f = ((p["fast_tau_s"], p["slow_tau_s"], p["fast_variance_fraction"])
                     if override is None else override)
    return (fast, slow), np.sqrt([f, 1 - f]), 0


def basis(x):
    x = np.asarray(x, dtype=float)
    angle = 2 * np.pi * np.remainder(x, C["period_m"]) / C["period_m"]
    w = np.sqrt(C["weights"])
    return np.stack([np.full_like(angle, w[0]), w[1] * np.cos(angle), w[1] * np.sin(angle),
                     w[2] * np.cos(2 * angle), w[2] * np.sin(2 * angle)], axis=-1)


def parity(t, rate):
    if not rate or len(t) < 2:
        yield 1.0, np.ones(len(t))
        return
    odd = -np.expm1(-2 * rate * np.diff(t)) / 2
    for bits in product((0, 1), repeat=len(odd)):
        flips = np.array(bits)
        signs = np.r_[np.cumprod((1 - 2 * flips)[::-1])[::-1], 1]
        yield np.prod(np.where(flips, odd, 1 - odd)), signs


@dataclass(frozen=True)
class Components:
    prior: np.ndarray
    speeds: np.ndarray
    group: np.ndarray
    cov: np.ndarray
    gain: np.ndarray
    factor: np.ndarray


def components(plan, law, *, anchored=False, override=None):
    """Observation covariance and, with anchored parity, Gaussian state at issue."""
    tau, weights, rate = parameters(law, override)
    prior, speeds, ids, cov, gain, factor = [], [], [], [], [], []
    jitter = (-plan.jitter, plan.jitter) if plan.jitter else (0,)
    n = len(plan.times)
    for u_idx, u in enumerate(plan.speeds):
        for j_idx, j in enumerate(jitter):
            t = plan.times + j * plan.pattern
            phi = basis(plan.position[:, 0] - u * t)
            lag = np.abs(np.subtract.outer(t, t))
            temporal = sum(w * w * np.exp(-lag / a) for a, w in zip(tau, weights, strict=True))
            before_signs = (phi @ phi.T) * temporal
            parity_times = np.r_[t, 0] if anchored else t
            for p, s in parity(parity_times, rate):
                s = s[:n]
                S = before_signs * np.outer(s, s) + plan.noise ** 2 * np.eye(n)
                prior.append(p / (len(plan.speeds) * len(jitter)))
                speeds.append(u)
                ids.append(u_idx * len(jitter) + j_idx)
                cov.append(S)
                if anchored:
                    cross = np.concatenate([phi * (w * s * np.exp(t / a))[:, None]
                                            for a, w in zip(tau, weights, strict=True)], axis=1)
                    gain.append(np.linalg.solve(S, cross))
                    remainder = np.eye(cross.shape[1]) - cross.T @ gain[-1]
                    if np.max(np.abs(remainder - remainder.T)) > P["thresholds"]["psd"]:
                        raise ValueError("non-symmetric conditional covariance")
                    factor.append(np.linalg.cholesky((remainder + remainder.T) / 2))
    return Components(*map(np.array, (prior, speeds, ids, cov, gain, factor)))


def log_density(plan, z, parts):
    n = len(plan.times)
    scalar = z[:, :n]
    if n:
        precision = np.linalg.inv(parts.cov)
        _, determinant = np.linalg.slogdet(parts.cov)
        quad = np.einsum("zi,cij,zj->zc", scalar, precision, scalar, optimize=True)
        logp = -0.5 * (quad + n * LOG2PI + determinant)
    else:
        logp = np.zeros((len(z), len(parts.prior)))
    if plan.velocity_sd is not None:
        v = (z[:, -1:] - parts.speeds) / plan.velocity_sd
        logp -= 0.5 * (v * v + LOG2PI) + np.log(plan.velocity_sd)
    return logp + np.log(parts.prior)


def standard_population(name, law, seed, arm, count, override=None):
    plan = schedule(name)
    parts = components(plan, law, override=override)
    g = generator(seed, arm)
    n = len(plan.times)
    gaussian = g.standard_normal((count, n))
    key = choose(parts.prior, g.random(count))
    z = np.empty((count, n))
    for i, S in enumerate(parts.cov):
        rows = key == i
        z[rows] = gaussian[rows] @ root(S).T
    if plan.velocity_sd is not None:
        v = parts.speeds[key] + g.normal(0, plan.velocity_sd, count)
        z = np.column_stack([z, v])
    return z


def project(states, weights):
    return np.einsum("...nk,n->...k", states, weights)


def path_burden(coeff, speed, time):
    field = np.empty((*coeff.shape[:-1], len(MID)))
    for u in np.unique(speed):
        where = speed == u
        field[where] = coeff[where] @ basis(MID - u * time).T
    return np.exp(-np.logaddexp(0, -field)).mean(axis=-1)


def code_log_mass(b, baseline):
    return np.interp(b, baseline["grid"], baseline["logs"]) - baseline["logs"].max()


def sample_truth(name, law, arm, baseline):
    """Direct sequential time evolution independent of forecast conditionals."""
    plan = schedule(name)
    count = P["truth_proposals"]
    seed = P["evaluation_seed"]
    idx = P["forecast_scenarios"].index(name)
    g = generator(seed, idx, arm)
    tau, weights, rate = parameters(law)
    times = np.r_[plan.times, 0, H]
    degree = len(tau)
    speed = np.array(plan.speeds)[g.integers(len(plan.speeds), size=count)]
    jitter = g.choice([-1, 1], size=count) * plan.jitter
    pattern = np.r_[plan.pattern, [0] * (len(H) + 1)]
    observed_time = times + jitter[:, None] * pattern
    states = g.standard_normal((count, degree, 5))
    rho_scale = np.asarray(tau)
    sign = np.ones(count)
    readings, burden = [], []
    initial = states.copy()
    for index, time in enumerate(times):
        if index:
            dt = observed_time[:, index] - observed_time[:, index - 1]
            decay = np.exp(-dt[:, None] / rho_scale)
            innovation = np.sqrt(-np.expm1(-2 * dt[:, None] / rho_scale))
            states = states * decay[..., None] + innovation[..., None] * g.standard_normal(states.shape)
            u = g.random(count)
            sign *= np.where(u < -0.5 * np.expm1(-2 * rate * dt), -1, 1)
        coeff = project(states, weights) * sign[:, None]
        if time < 0:
            xi = plan.position[index, 0] - speed * observed_time[:, index]
            readings.append(np.sum(coeff * basis(xi), axis=1) + g.normal(0, plan.noise, count))
        else:
            burden.append(path_burden(coeff, speed, time))
    if plan.velocity_sd is not None:
        readings.append(speed + g.normal(0, plan.velocity_sd, count))
    results = np.array(burden).T
    valid = np.flatnonzero(np.log(g.random(count)) < code_log_mass(results[:, 0], baseline))
    selected = valid[:P["evaluation_rows_per_law"]]
    if len(selected) != P["evaluation_rows_per_law"]:
        raise ValueError("locked truth roster incomplete")
    ids = np.column_stack([np.full(len(selected), arm), selected])
    return ids, np.array(readings).T[selected], results[selected], speed[selected], initial[selected].reshape(
        len(selected), degree * 5)


def predict_particle(plan, law, parts, z, random):
    normal, uniforms = random
    ncomp = len(parts.prior)
    n = len(plan.times)
    tau, weights, rate = parameters(law)
    degree = len(tau)
    logp = log_density(plan, z, parts)
    evidence = logsum(logp)
    index = choose(np.exp(logp - evidence[:, None]), uniforms[..., 0])
    speed = parts.speeds[index]
    states = np.empty((*index.shape, 5 * degree))
    for selected in range(ncomp):
        row, col = np.nonzero(index == selected)
        means = z[:, :n] @ parts.gain[selected]
        states[row, col] = means[row] + normal[0, row, col, :5 * degree] @ parts.factor[selected].T
    states = states.reshape(*index.shape, degree, 5)
    burden = [path_burden(project(states, weights), speed, 0)]
    sign = np.ones_like(speed)
    for j, (now, before) in enumerate(zip(H, (0, *H[:-1]), strict=True), 1):
        dt = now - before
        decay = np.exp(-dt / np.array(tau))[:, None]
        innovation = np.sqrt(-np.expm1(-2 * dt / np.array(tau)))[:, None]
        states = states * decay + innovation * normal[j, :, :, :5 * degree].reshape(states.shape)
        sign *= np.where(uniforms[..., j] < -0.5 * np.expm1(-2 * rate * dt), -1, 1)
        burden.append(path_burden(project(states, weights) * sign[..., None], speed, now))
    return np.stack(burden, axis=-1), evidence, parts.group[index]
