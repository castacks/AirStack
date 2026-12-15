"""Finite spectral covariance and Gaussian conditioning for T79 CPU fixtures."""

import numpy as np


def relaxation_rates(k, baseline, mixing=0.0, dissipation=0.0, diffusivity=0.0):
    """Angular wavenumber vectors, an intercept, C_m, epsilon and kappa."""
    coefficients = np.array([baseline, mixing, dissipation, diffusivity], dtype=float)
    if not np.isfinite(coefficients).all() or np.any(coefficients < 0):
        raise ValueError("relaxation coefficients must be finite and nonnegative")
    magnitude = np.linalg.norm(k, axis=-1)
    return baseline + mixing * (dissipation * magnitude**2)**(1 / 3) + diffusivity * magnitude**2


def ou_step(dt, rates, omega, power):
    """Return complex multiplier and E|innovation|^2 for each independent mode."""
    rates, omega, power = np.broadcast_arrays(rates, omega, power)
    if (not np.isfinite(dt) or dt < 0 or not np.isfinite([rates, omega, power]).all()
            or np.any(rates < 0) or np.any(power < 0)):
        raise ValueError("invalid OU transition")
    return np.exp(-(rates + 1j * omega) * dt), -power * np.expm1(-2 * rates * dt)


def point_response(k, origin):
    """Weights for a point before multiplication by the mode amplitudes."""
    return np.exp(1j * (np.asarray(k) @ np.asarray(origin)))


def ray_response(k, origin, direction, length):
    """Exact line-integral weights. np.sinc uses sin(pi*x)/(pi*x)."""
    k = np.asarray(k, dtype=float)
    direction = np.asarray(direction, dtype=float)
    if (not np.isfinite(length) or length < 0 or direction.shape != (k.shape[-1],)
            or not np.isclose(np.linalg.norm(direction), 1, rtol=0, atol=1e-12)):
        raise ValueError("ray requires a finite nonnegative length and a unit direction")
    half_phase = (k @ direction) * length / 2
    return length * point_response(k, origin) * np.exp(1j * half_phase) * np.sinc(half_phase / np.pi)


def stationary_covariance(times, responses, weights_zero, k, power, velocity, *,
                          rates=None, sweeping_speed=None, zero_power=0.0, zero_rate=0.0):
    """Real covariance of asynchronous point and ray observations.

    Keep exactly one representative of each nonzero +/- pair. Use rates for OU
    or sweeping_speed for the Gaussian RS kernel. weights_zero holds the
    operator's DC weight, e.g. one at a point and length for a ray integral.
    """
    times = np.asarray(times, dtype=float)
    responses = np.asarray(responses, dtype=complex)
    weights_zero = np.asarray(weights_zero, dtype=float)
    k = np.asarray(k, dtype=float)
    power = np.asarray(power, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    if (k.ndim != 2 or times.ndim != 1 or weights_zero.shape != times.shape
            or responses.shape != (times.size, len(k)) or power.shape != (len(k),)
            or velocity.shape != (k.shape[1],)):
        raise ValueError("incompatible observations and mode arrays")
    if (not all(np.isfinite(x).all() for x in (times, responses, weights_zero, k, power, velocity,
                                              [zero_power, zero_rate]))
            or np.any(power < 0) or min(zero_power, zero_rate) < 0
            or len(np.unique(np.concatenate((k, -k)), axis=0)) != 2 * len(k)):
        raise ValueError("require nonnegative powers and one representative per nonzero mode pair")
    if (rates is None) == (sweeping_speed is None):
        raise ValueError("choose exactly one temporal kernel")
    lag = times[:, None] - times[None, :]
    if rates is not None:
        rates = np.broadcast_to(rates, power.shape)
        if not np.isfinite(rates).all() or np.any(rates < 0):
            raise ValueError("invalid OU rates")
        attenuation = np.exp(-np.abs(lag)[..., None] * rates)
    else:
        if not np.isfinite(sweeping_speed) or sweeping_speed < 0:
            raise ValueError("invalid sweeping speed")
        width = sweeping_speed * np.linalg.norm(k, axis=1)
        attenuation = np.exp(-0.5 * (lag[..., None] * width)**2)
    phase = np.exp(-1j * lag[..., None] * (k @ velocity))
    covariance = 2 * np.real(np.sum(
        responses[:, None, :] * responses[None, :, :].conj() * power * phase * attenuation,
        axis=-1,
    ))
    covariance += zero_power * np.outer(weights_zero, weights_zero) * np.exp(-zero_rate * np.abs(lag))
    return (covariance + covariance.T) / 2


def conditional_moments(mean, covariance, observed, noise):
    """Condition query rows, placed after observed rows, on Gaussian measurements.

    The innovation covariance must be positive definite. Redundant noiseless
    rows require their own support/consistency treatment before conditioning.
    """
    mean = np.asarray(mean, dtype=float)
    covariance = np.asarray(covariance, dtype=float)
    observed = np.asarray(observed, dtype=float)
    noise = np.asarray(noise, dtype=float)
    n = observed.size
    if (mean.ndim != 1 or observed.ndim != 1 or n > mean.size
            or covariance.shape != (mean.size, mean.size) or noise.shape != (n, n)):
        raise ValueError("incompatible Gaussian observation arrays")
    if n == 0:
        return mean.copy(), covariance.copy()
    cross = covariance[n:, :n]
    factor = np.linalg.cholesky(covariance[:n, :n] + noise)
    whitened_cross = np.linalg.solve(factor, cross.T)
    innovation = np.linalg.solve(factor, observed - mean[:n])
    posterior = covariance[n:, n:] - whitened_cross.T @ whitened_cross
    return mean[n:] + whitened_cross.T @ innovation, (posterior + posterior.T) / 2
