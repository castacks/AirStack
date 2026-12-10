"""Linear scalar operators and Gaussian-mixture laws for T62."""
from dataclasses import dataclass
from itertools import product
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
T61 = HERE.parent / "dependence-sensitivity"
P = json.loads((HERE / "protocol.json").read_text())
LAW = json.loads((T61 / "protocol.json").read_text())["laws"]
C = json.loads((ROOT / "m08/config.json").read_text())
NAMES = P["arms"]
H = P["forecast_horizons_s"]
MID = (np.arange(C["segments"]) + 0.5) * C["length_m"] / C["segments"]
DIMS = (1 + len(H)) * len(MID)
GAUSSIAN_CONSTANT = np.log(2 * np.pi)
FRAME = "longitudinal-transverse-metres"
CLOCK = "issue-relative-seconds"


@dataclass(frozen=True)
class Support:
    xyz: np.ndarray
    map: np.ndarray


def make_support(groups):
    size = sum(len(group) for group in groups)
    matrix = np.zeros((len(groups), size))
    start = 0
    for idx, group in enumerate(groups):
        matrix[idx, start:start + len(group)] = 1 / len(group)
        start += len(group)
    return Support(np.array([point for group in groups for point in group], dtype=float), matrix)


def design(name):
    if name in P["designs"]:
        return P["designs"][name]
    variant = P["geometry_variants"][name]
    return P["designs"][variant["base"]] | variant


def read_operator(name, events, *, frame, clock, source_kind):
    spec = design(name)
    points = np.asarray(events, dtype=float)
    if clock != CLOCK or points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("invalid clock or support")
    if (points[:, 2] > 0).any():
        raise ValueError("reading after issue")
    if frame != FRAME or not np.array_equal(points[:, :2], np.asarray(spec["event"])[:, :2]):
        raise ValueError("coordinate support mismatch")
    if not np.array_equal(points[:, 2], np.asarray(spec["event"])[:, 2]):
        raise ValueError("exposure time mismatch")
    if source_kind != spec["kind"]:
        raise ValueError("unqualified scalar-to-path conversion")
    if "mapped_speed_m_s" in spec:
        expected = spec["anchor_m"] + spec["mapped_speed_m_s"] * points[:, 2]
        if not np.array_equal(points[:, 0], expected):
            raise ValueError("wrong co-moving map")
    groups = [[tuple(row)] for row in points]
    if source_kind == "line":
        delta = spec["length_m"] / spec["segments"]
        groups = [[(x + (i + 0.5) * delta, y, t) for i in range(spec["segments"])]
                  for x, y, t in points]
    return make_support(groups)


def support_for(name):
    spec = design(name)
    return read_operator(name, spec["event"], frame=FRAME, clock=CLOCK, source_kind=spec["kind"])


TARGET = make_support([[(x, 0, t)] for t in (0, *H) for x in MID])


def combined(left, right):
    rows, cols = left.map.shape
    height, width = right.map.shape
    mapping = np.zeros((rows + height, cols + width))
    mapping[:rows, :cols] = left.map
    mapping[rows:, cols:] = right.map
    return Support(np.vstack([left.xyz, right.xyz]), mapping)


def matrices(support, law, noise, noisy_columns, *, speed=1.0, tau=None):
    """Return weights and output covariances with independent reading noise."""
    locations = support.xyz
    x, y, t = locations.T
    material = x - speed * t
    separation = material[:, None] - material
    lag = np.abs(t[:, None] - t)
    phase = 2 * np.pi * separation / C["period_m"]
    spatial = sum(w * np.cos(i * phase) for i, w in enumerate(C["weights"]))
    nominal = C["tau_s"] if tau is None else tau
    if law == "spatial":
        p = LAW[law]
        angle = p["rotation_rad"] * (-np.expm1(-np.maximum(-material, 0) / p["upstream_length_m"])
                                      + np.tanh(y / p["crosswind_length_m"]))
        spatial *= np.cos(angle[:, None] - angle)
    if law == "multiscale":
        p = LAW[law]
        w = p["fast_variance_fraction"]
        time_cov = w * np.exp(-lag / p["fast_tau_s"]) + (1 - w) * np.exp(-lag / p["slow_tau_s"])
    else:
        tau_carrier = LAW[law]["carrier_tau_s"] if law == "switching" else nominal
        time_cov = np.exp(-lag / tau_carrier)
    base = spatial * time_cov
    index = np.arange(noisy_columns)
    if law != "switching":
        mapped = support.map @ base @ support.map.T
        mapped[index, index] += noise ** 2
        return np.array([1.0]), np.array([mapped])

    times, inverse = np.unique(t, return_inverse=True)
    odd = -np.expm1(-2 * LAW[law]["flip_rate_s_inv"] * np.diff(times)) / 2
    weights, covariances = [], []
    for flips in product((0, 1), repeat=len(odd)):
        weights.append(np.prod(np.where(flips, odd, 1 - odd)))
        sign = np.r_[1, np.cumprod(1 - 2 * np.array(flips, dtype=int))][inverse]
        mapped = support.map @ (base * sign[:, None] * sign) @ support.map.T
        mapped[index, index] += noise ** 2
        covariances.append(mapped)
    return np.array(weights), np.array(covariances)


def root(cov):
    if not np.isfinite(cov).all() or not np.allclose(cov, cov.T, atol=P["numeric"]["psd"], rtol=0):
        raise ValueError("nonfinite or asymmetric covariance")
    eigen, vec = np.linalg.eigh((cov + cov.T) / 2)
    if min(eigen) < -P["numeric"]["psd"]:
        raise ValueError("indefinite covariance")
    return vec * np.sqrt(np.maximum(eigen, 0))


def logsum(values, axis=-1):
    top = np.max(values, axis=axis, keepdims=True)
    if not np.isfinite(top).all():
        raise ValueError("invalid log density")
    return np.squeeze(top, axis=axis) + np.log(np.sum(np.exp(values - top), axis=axis))


def normal_logpdf(z, covariance):
    factor = np.linalg.cholesky(covariance)
    white = np.linalg.solve(factor, z.T).T
    return -0.5 * (np.sum(white * white, axis=1) + z.shape[1] * GAUSSIAN_CONSTANT
                   + 2 * np.log(np.diag(factor)).sum())


def log_components(z, weights, covariances):
    return np.column_stack([np.log(w) + normal_logpdf(z, cov)
                            for w, cov in zip(weights, covariances, strict=True)])


def choose(prob, uniforms):
    # The last category receives any residue from summation roundoff.
    strictly_before = np.cumsum(prob, axis=-1)[..., :-1]
    if prob.ndim == 2:
        strictly_before = strictly_before[:, None, :]
    return np.sum(uniforms[..., None] >= strictly_before, axis=-1)


def sample(weights, factors, normals, uniforms):
    choice = choose(weights, uniforms)
    out = np.empty_like(normals)
    for i, factor in enumerate(factors):
        selected = choice == i
        out[selected] = normals[selected] @ factor.T
    return out


def generator(seed, *indices):
    return np.random.Generator(np.random.PCG64(np.random.SeedSequence([seed, *indices])))


def scalar_burden(latent):
    if not np.isfinite(latent).all():
        raise ValueError("invalid latent field")
    return np.exp(-np.logaddexp(0, -latent)).reshape(*latent.shape[:-1], -1, len(MID)).mean(axis=-1)


def validate_roster(keys, state):
    if len(np.unique(keys, axis=0)) != len(keys) or len(np.unique(state, axis=0)) != len(state):
        raise ValueError("duplicated independent histories")
