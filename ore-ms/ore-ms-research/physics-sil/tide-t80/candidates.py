"""Controlled T80 fixture and configurable factorial construction."""

import math

import numpy as np

from model import SpectralOU

M05_WEIGHTS = (0.2, 0.5, 0.3)
# These ratios distribute the non-DC power. They are illustrative.
EXTENDED_RATIOS = (5, 3, 4, 2)


def candidates(*, period_m=64, velocity_m_s=1, tau_s=6, sigma=1,
               beta=0.4, ratios=EXTENDED_RATIOS, latent_mean=0):
    """Use M05 relative powers and preserve its DC contribution in every arm."""
    ratios = tuple(ratios)
    if (len(ratios) <= 2 or not np.isfinite(ratios).all() or min(ratios) < 0
            or not any(ratios[2:]) or not np.isfinite([tau_s, sigma, beta]).all()
            or tau_s <= 0 or sigma < 0 or beta < 0):
        raise ValueError("invalid comparison parameters")
    mass = math.fsum(ratios)
    variance = sigma**2
    original = tuple(variance * weight / 2 for weight in M05_WEIGHTS[1:])
    budget = math.fsum(original)
    extended = tuple(budget * (weight / mass) for weight in ratios)
    return {
        name: SpectralOU(period_m, velocity_m_s, 1 / tau_s, mixing,
                         variance * M05_WEIGHTS[0], spectrum, latent_mean)
        for name, mixing, spectrum in (
            ("C00", 0, original), ("C10", beta, original),
            ("C01", 0, extended), ("C11", beta, extended))
    }
