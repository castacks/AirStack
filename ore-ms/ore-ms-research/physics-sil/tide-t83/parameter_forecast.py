"""T83 discrete joint state–parameter forecasts through the T81 interface."""

from dataclasses import dataclass
from pathlib import Path
import sys
from types import FunctionType

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t82"))
from analysis import model
from adapter import burden, dynamics, predict

HORIZONS = dynamics.HORIZONS
MEASURES = (.025, .5, .975)
METHODS = {"joint", "RGB", "LWIR", "persistence", "physics_prior", "climatology"}


def normals(seed, count):
    """Interleave antithetic pairs so every even prefix stays balanced."""
    if not isinstance(count, int) or count < 2 or count % 2:
        raise ValueError("draw count must be a positive even integer")
    draws = np.random.default_rng(seed).standard_normal((count // 2, len(HORIZONS), 9))
    return np.stack((draws, -draws), axis=1).reshape(count, len(HORIZONS), 9)


def propagate(parameters, draws):
    """A single parameter node applies to all transitions in each row."""
    spectral = model(parameters)
    draws = np.asarray(draws, dtype=float)
    if (draws.ndim != 3 or draws.shape[1:] != (len(HORIZONS), spectral.size)
            or not len(draws) or not np.isfinite(draws).all()):
        raise ValueError("invalid coherent draw array")
    state = draws[:, 0] * np.sqrt(spectral.diagonal)
    output = [burden(spectral, state)]
    for j, (a, b) in enumerate(zip(HORIZONS, HORIZONS[1:]), 1):
        move, noise = spectral.transition(b - a)
        state = state @ move.T + draws[:, j] * np.sqrt(noise)
        output.append(burden(spectral, state))
    return np.column_stack(output)


def normalize(mass):
    mass = np.asarray(mass, dtype=float)
    if mass.size == 0 or not np.isfinite(mass).all() or np.any(mass < 0) or not mass.max():
        raise ValueError("weights must be finite nonnegative with positive total")
    scaled = mass / mass.max()
    return scaled / scaled.sum()


def quantiles(paths, mass, probabilities=MEASURES):
    """Generalized inverse of the pooled empirical CDF."""
    sorted_rows = np.argsort(paths, axis=0, kind="stable")
    sorted_values = np.take_along_axis(paths, sorted_rows, axis=0)
    cdf = np.cumsum(mass[sorted_rows], axis=0)
    return np.array([[sorted_values[np.searchsorted(cdf[:, j], p * cdf[-1, j]), j]
                      for p in probabilities] for j in range(paths.shape[1])])


def moments(paths, mass):
    mean = mass @ paths
    centered = paths - mean
    return mean, (centered.T * mass) @ centered


@dataclass(frozen=True)
class JointForecast:
    """A discrete quadrature joint law, with weights indexed by node and draw."""

    paths: np.ndarray
    weights: np.ndarray
    rows: tuple
    evidence_relative_to_grid_max: np.ndarray

    def summarize(self):
        node_mass = self.weights.sum(axis=1)
        means, covs = [], []
        for paths, weights, mass in zip(self.paths, self.weights, node_mass, strict=True):
            mean, cov = moments(paths, weights / mass) if mass else (
                np.zeros(len(HORIZONS)), np.zeros((len(HORIZONS), len(HORIZONS))))
            means.append(mean)
            covs.append(cov)
        means = np.array(means)
        mean, between = moments(means, node_mass)
        within = np.einsum("i,ijk->jk", node_mass, covs)
        return {"parameter_weights": node_mass, "conditional_means": means,
                "conditional_covariances": np.array(covs), "mean": mean,
                "within": within, "between": between, "covariance": within + between,
                "quantiles": quantiles(self.paths.reshape(-1, len(HORIZONS)), self.weights.ravel())}


class ConditionedMass(tuple):
    """Distinguish accepted joint weights from the frozen uniform placeholder."""


class ForecastBank:
    """A collection of fixed-node coherent paths and explicit prior masses."""

    def __init__(self, parameters, probabilities, paths):
        self.parameters = tuple(tuple(p) for p in parameters)
        for node in self.parameters:
            model(node)
        self.paths = np.asarray(paths, dtype=float)
        if (self.paths.ndim != 3 or self.paths.shape[2] != len(HORIZONS)
                or self.paths.shape[0] != len(self.parameters) or self.paths.shape[1] == 0
                or not np.isfinite(self.paths).all() or np.any(self.paths < 0) or np.any(self.paths > 1)):
            raise ValueError("invalid component path bank")
        prior = normalize(probabilities)
        if prior.shape != (len(self.parameters),):
            raise ValueError("one prior mass per parameter node is required")
        self.prior = prior
        self.issue = self.paths[:, :, 0]
        self.pooled = self.paths.reshape(-1, len(HORIZONS))
        self.prior_joint = np.repeat(prior[:, None], self.paths.shape[1], axis=1) / self.paths.shape[1]
        self.orders = tuple(np.argsort(self.pooled, axis=0, kind="stable").T)

    @classmethod
    def integrate(cls, parameters, probabilities, draws):
        parameters = tuple(parameters)
        return cls(parameters, probabilities, [propagate(p, draws) for p in parameters])

    def likelihood_weights(self, logs):
        """Use frozen linear log interpolation and grid-max stabilization."""
        logs = np.asarray(logs, dtype=float)
        if logs.shape != (predict.COUNT,) or not np.isfinite(logs).all():
            raise ValueError("invalid frozen log-likelihood grid")
        relative = np.exp(np.interp(self.issue, predict.GRID, logs) - logs.max())
        evidence = relative.mean(axis=1)
        unnormalized = self.prior_joint * relative
        return (normalize(unnormalized) if unnormalized.any() else None), evidence

    def forecast(self, issue_row, method="joint"):
        if method not in METHODS:
            raise ValueError("unsupported parameter-aware M08 method")
        evidence = np.ones(len(self.parameters))
        accepted = self.prior_joint
        attempted = False

        def weights(logs, _support):
            nonlocal attempted, evidence
            attempted = True
            joint, evidence = self.likelihood_weights(logs)
            if joint is None:
                return (), 0.0
            return ConditionedMass(joint.ravel()), float(1 / np.sum(joint**2))

        def marginals(paths, orders, mass, policy_method):
            nonlocal accepted
            if isinstance(mass, ConditionedMass):
                accepted = np.asarray(mass).reshape(self.prior_joint.shape)
            return predict.marginals(paths, orders, accepted.ravel(), policy_method)

        namespace = dict(vars(predict), bank=lambda _tau, _sigma: (self.pooled, self.orders),
                         weights=weights, marginals=marginals)
        policy = FunctionType(predict.forecast.__code__, namespace, predict.forecast.__name__)
        rows = tuple(policy(issue_row, method))
        if rows[0][1] == "abstain":
            return None, rows
        status = rows[0][1]
        if status in {"prior_only", "prior_fallback"} and not attempted:
            ess = float(1 / np.sum(self.prior_joint**2))
            rows = tuple((h, s, flags, ess, samples) for h, s, flags, _, samples in rows)
        paths = (np.repeat(self.paths[:, :, :1], len(HORIZONS), axis=2)
                 if method in {"persistence", "climatology"} else self.paths)
        return JointForecast(paths, accepted, rows, evidence), rows
