"""T79 longitudinal Fourier OU model in metres and seconds."""

from dataclasses import dataclass
from statistics import NormalDist

import numpy as np


def vector(value, size):
    value = np.asarray(value, dtype=float)
    if value.shape != (size,) or not np.isfinite(value).all():
        raise ValueError("expected a finite vector of the specified size")
    return value


def covariance(value, size):
    value = np.asarray(value, dtype=float)
    if value.shape != (size, size) or not np.isfinite(value).all():
        raise ValueError("invalid covariance shape or entries")
    if size == 0:
        return value
    scale = np.max(np.abs(value))
    tolerance = 32 * size * np.finfo(float).eps
    if scale:
        scaled = value / scale
        if (np.max(np.abs(scaled - scaled.T)) > tolerance
                or np.linalg.eigvalsh((scaled + scaled.T) / 2)[0] < -tolerance):
            raise ValueError("covariance must be symmetric positive semidefinite")
    return value / 2 + value.T / 2


@dataclass(frozen=True)
class Observation:
    """Point, integral or average. Direction is +1 or -1 along the axis."""

    origin_m: float
    kind: str = "point"
    length_m: float = 0.0
    direction: int = 1

    def __post_init__(self):
        if (not np.isfinite([self.origin_m, self.length_m]).all()
                or self.direction not in (-1, 1)
                or self.kind not in ("point", "integral", "average")
                or self.length_m < 0
                or (self.kind == "point" and self.length_m != 0)
                or (self.kind == "average" and self.length_m == 0)):
            raise ValueError("invalid longitudinal observation geometry")


@dataclass(frozen=True)
class Gaussian:
    mean: np.ndarray
    covariance: np.ndarray

    def intervals(self, mass=0.95):
        """Central marginal intervals, one row per forecast target."""
        if not 0 < mass < 1:
            raise ValueError("interval mass must lie strictly between zero and one")
        radius = -NormalDist().inv_cdf((1 - mass) / 2) * np.sqrt(
            np.maximum(0, self.covariance.diagonal()))
        return np.column_stack((self.mean - radius, self.mean + radius))


@dataclass(frozen=True)
class SpectralOU:
    """Centered state [A0, Re(A1), Im(A1), ...] in the fixed spatial frame.

    Each positive harmonic power is E|An|². Its conjugate contributes the
    same power to the field. DC uses one real coefficient with variance P0.
    """

    period_m: float
    velocity_m_s: float
    lambda0_s_inv: float
    beta: float
    zero_power: float
    positive_powers: tuple[float, ...]
    latent_mean: float = 0.0

    def __post_init__(self):
        powers = tuple(self.positive_powers)
        object.__setattr__(self, "positive_powers", powers)
        if (not np.isfinite([self.period_m, self.velocity_m_s, self.lambda0_s_inv,
                             self.beta, self.zero_power, self.latent_mean, *powers]).all()
                or min(self.period_m, self.lambda0_s_inv) <= 0
                or min(self.beta, self.zero_power, *powers) < 0
                or not np.isfinite(self.k).all()
                or not np.isfinite(self.rates).all()
                or not np.isfinite(self.k * self.velocity_m_s).all()
                or not np.isfinite(self.point_variance)):
            raise ValueError("invalid spectral OU parameters")

    @property
    def k(self):
        return 2 * np.pi * np.arange(1, len(self.positive_powers) + 1) / self.period_m

    @property
    def rates(self):
        return self.lambda0_s_inv + self.beta * self.k ** (2 / 3)

    @property
    def diagonal(self):
        return np.r_[self.zero_power, np.repeat(np.array(self.positive_powers) / 2, 2)]

    @property
    def size(self):
        return 1 + 2 * len(self.positive_powers)

    @property
    def point_variance(self):
        return self.zero_power + 2 * sum(self.positive_powers)

    def prior(self):
        return Gaussian(np.zeros(self.size), np.diag(self.diagonal))

    def stationary(self, rng, *, count=None):
        shape = (self.size,) if count is None else (count, self.size)
        return rng.standard_normal(shape) * np.sqrt(self.diagonal)

    def coefficients(self, state):
        """Return complex coefficients ordered from negative to positive n."""
        state = vector(state, self.size)
        positive = state[1::2] + 1j * state[2::2]
        return np.r_[positive[::-1].conj(), state[0], positive]

    def transition(self, seconds):
        """Return real transition F and process-noise diagonal for dt >= 0."""
        if not np.isfinite(seconds) or seconds < 0:
            raise ValueError("expected a finite nonnegative interval")
        phase = -self.k * self.velocity_m_s * seconds
        rates = np.r_[self.lambda0_s_inv, np.repeat(self.rates, 2)]
        decay = np.exp(-seconds * rates)
        transition = np.diag(decay)
        real, imag = np.arange(1, self.size, 2), np.arange(2, self.size, 2)
        transition[real, real] = transition[imag, imag] = decay[real] * np.cos(phase)
        transition[imag, real] = decay[real] * np.sin(phase)
        transition[real, imag] = -transition[imag, real]
        return transition, -self.diagonal * np.expm1(-2 * rates * seconds)

    def advance(self, state, seconds, rng=None):
        """Propagate a state or batch. With no RNG, return the conditional mean."""
        state = np.asarray(state, dtype=float)
        if state.ndim == 0 or state.shape[-1] != self.size or not np.isfinite(state).all():
            raise ValueError("invalid spectral state")
        transition, noise = self.transition(seconds)
        result = state @ transition.T
        if rng is not None and seconds > 0:
            result += rng.standard_normal(state.shape) * np.sqrt(noise)
        return result

    def operator(self, observations):
        """Return real response matrix and deterministic offsets."""
        observations = tuple(observations)
        rows = np.empty((len(observations), self.size))
        k = self.k
        for row, obs in zip(rows, observations, strict=True):
            scale = obs.length_m if obs.kind == "integral" else 1.0
            half_phase = k * obs.direction * obs.length_m / 2
            response = scale * np.exp(1j * (k * (obs.origin_m % self.period_m) + half_phase))
            response *= np.sinc(half_phase / np.pi)
            row[0], row[1::2], row[2::2] = scale, 2 * response.real, -2 * response.imag
        return rows, self.latent_mean * rows[:, 0]

    def observe(self, state, observations):
        rows, offset = self.operator(observations)
        return rows @ vector(state, self.size) + offset

    def stationary_covariance(self, lag_s, later, earlier):
        """Cross-covariance for signed t_later minus t_earlier."""
        left, _ = self.operator(later)
        right, _ = self.operator(earlier)
        transition, _ = self.transition(abs(lag_s))
        cross = transition * self.diagonal
        return left @ (cross if lag_s >= 0 else cross.T) @ right.T

    def condition(self, observations, values, noise, prior=None):
        """Condition the issue-time state on simultaneous linear measurements."""
        prior = self.prior() if prior is None else prior
        mean = vector(prior.mean, self.size)
        prior_cov = covariance(prior.covariance, self.size)
        rows, offset = self.operator(observations)
        count = len(rows)
        values = vector(values, count)
        noise = covariance(noise, count)
        cross = prior_cov @ rows.T
        try:
            factor = np.linalg.cholesky(rows @ cross + noise)
        except np.linalg.LinAlgError as error:
            raise ValueError("innovation covariance must be positive definite") from error
        gain = np.linalg.solve(factor.T, np.linalg.solve(factor, cross.T)).T
        residual = np.eye(self.size) - gain @ rows
        # Joseph form avoids subtracting nearly equal positive matrices.
        posterior = residual @ prior_cov @ residual.T + gain @ noise @ gain.T
        return Gaussian(mean + gain @ (values - offset - rows @ mean),
                        (posterior + posterior.T) / 2)

    def forecast(self, queries, posterior=None):
        """Return a joint Gaussian for (seconds since issue, Observation) rows."""
        posterior = self.prior() if posterior is None else posterior
        mean = vector(posterior.mean, self.size)
        state_cov = covariance(posterior.covariance, self.size)
        queries = tuple(queries)
        rows, offsets = self.operator(obs for _, obs in queries)
        times = [time for time, _ in queries]
        transitions = [self.transition(time) for time in times]
        covariances = [f @ state_cov @ f.T + np.diag(q) for f, q in transitions]
        means = np.array([row @ f @ mean for row, (f, _) in zip(rows, transitions, strict=True)])
        joint = np.empty((len(rows), len(rows)))
        for i, left in enumerate(rows):
            for j in range(i + 1):
                right = rows[j]
                propagation, _ = self.transition(abs(times[i] - times[j]))
                cross = (propagation @ covariances[j] if times[i] >= times[j]
                         else covariances[i] @ propagation.T)
                joint[i, j] = joint[j, i] = left @ cross @ right
        return Gaussian(means + offsets, joint)
