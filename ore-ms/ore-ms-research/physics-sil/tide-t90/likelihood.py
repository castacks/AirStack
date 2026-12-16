"""Encoded likelihood for the declared T87/T89 10 m target observation."""
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np
from scipy.special import gammaln, log_ndtr, logsumexp, xlogy

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t89"))
from qualify import format_codes, t87

TOP = 4095
NATIVE_TOP = 16383
RGB_WELL = t87.P["rgb"]["saturation_e"]
READ_E = t87.P["rgb"]["read_noise_e_rms"]
DOMAIN = "t87-t89-fixed-10m-v1"
SCALE = t87.FOG["beta550_per_burden_m_inv"][1]


@lru_cache(maxsize=1)
def thermal_window():
    band = t87.bands()[3]
    return tuple(float(band.weight @ t87.planck(band.wavelength, t))
                 for t in t87.LWIR["radiance_window_K"])


@lru_cache(maxsize=1)
def native_thermal_edges():
    native = np.zeros((NATIVE_TOP+1, 4), dtype=np.uint16)
    native[:, 3] = np.arange(NATIVE_TOP+1)
    adapted, _ = format_codes(native, np.ones(NATIVE_TOP+1, dtype=bool))
    return np.searchsorted(adapted[:, 3], np.arange(TOP+2))


def edges(code, thermal):
    if thermal:
        start, end = native_thermal_edges()[code:code+2]
        lo, hi = thermal_window()
        step = (hi-lo)/NATIVE_TOP
    else:
        start, end = code, code+1
        lo, step = 0, RGB_WELL/TOP
    return (-np.inf if code == 0 else lo+(start-.5)*step,
            np.inf if code == TOP else lo+(end-.5)*step)


def normal_bin_log(lower, upper, mean, sigma):
    """log mass for a normal interval, reflecting upper-tail bins."""
    a, b = (lower-mean)/sigma, (upper-mean)/sigma
    left, right = np.where(a >= 0, -b, a), np.where(a >= 0, -a, b)
    high, low = log_ndtr(right), log_ndtr(left)
    return high + np.log(-np.expm1(low-high))


def rgb_log_mass(lower, upper, mean):
    mean = np.asarray(mean, dtype=float)
    finite_edge = upper if np.isfinite(upper) else lower
    limit = max(0., float(mean.max()), finite_edge)
    n = np.arange(int(np.ceil(limit + 16*np.sqrt(limit)+64))+1)
    bin_log = normal_bin_log(lower, upper, n, READ_E)
    poisson_log = xlogy(n, mean[..., None]) - mean[..., None] - gammaln(n+1)
    return logsumexp(poisson_log+bin_log, axis=-1)


def signal(burden):
    """Conditional means in electrons (RGB) and W m^-2 sr^-1 (LWIR)."""
    bands = t87.bands()
    surface = t87.FIX["surfaces"]["target"]
    terms = np.stack([t87.surface_observation(band, i, surface, 10., burden, SCALE)
                      for i, band in enumerate(bands)], axis=-2)
    return np.concatenate((t87.rgb_electrons(terms[..., :3, 3]),
                           terms[..., 3:4, 1] + terms[..., 3:4, 2]), axis=-1)


def sigma(mean):
    return np.concatenate((np.sqrt(mean[..., :3]+READ_E**2),
                           np.full_like(mean[..., 3:4], t87.lwir_sigma(t87.bands()[3]))), axis=-1)


def log_mass(codes, burden):
    means = signal(burden)
    # Omit absent and rail codes for conditioning, as required by frozen eligibility.
    result = np.zeros(means.shape[:-1])
    for i, code in enumerate(codes):
        if code is None or code in (0, TOP):
            continue
        lower, upper = edges(code, i == 3)
        channel = means[..., i]
        result += (rgb_log_mass(lower, upper, channel) if i < 3 else
                   normal_bin_log(lower, upper, channel, t87.lwir_sigma(t87.bands()[3])))
    return result
