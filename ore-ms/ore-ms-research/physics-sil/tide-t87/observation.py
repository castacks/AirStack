"""T87 homogeneous fog, opaque first hits and four spectral detector channels."""
from dataclasses import dataclass
from functools import lru_cache
import json
from pathlib import Path
import sys

import miepython
import numpy as np
from scipy.constants import Planck, Boltzmann, c
from scipy.special import roots_legendre

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
sys.path.append(str(RESEARCH / "m04"))
from geometry import Camera, Rectangle, hits

P = json.loads((HERE / "parameters.json").read_text())
WATER = np.loadtxt(HERE / "water.csv", delimiter=",", skiprows=1)
FOG, RGB, LWIR, FIX = (P[key] for key in ("fog", "rgb_model", "lwir_model", "fixture"))
BANDS = (*RGB["bands_um"], P["lwir"]["passband_um"])
CHANNELS = ("R", "G", "B", "LWIR")


def planck(wavelength_um, temperature_K):
    wavelength_m = np.asarray(wavelength_um) * 1e-6
    exponent = Planck * c / (wavelength_m * Boltzmann * temperature_K)
    return 2 * Planck * c**2 * 1e-6 / (wavelength_m**5 * np.expm1(exponent))


def quadrature(start, end, order):
    nodes, weights = roots_legendre(order)
    return (start + end) / 2 + (end - start) / 2 * nodes, (end - start) / 2 * weights


def band_nodes(bounds, order):
    start, end = bounds
    knots = [start, *WATER[(WATER[:, 0] > start) & (WATER[:, 0] < end), 0], end]
    pieces = [quadrature(a, b, order) for a, b in zip(knots, knots[1:])]
    return tuple(np.concatenate(column) for column in zip(*pieces))


def cross_sections(wavelength_um, median_radius_um, radius_order):
    """Number-weighted extinction and scattering cross-sections in m²."""
    sigma = np.log(FOG["geometric_sigma"])
    cutoff = FOG["log_sigma_cutoff"]
    offset, weight = quadrature(-cutoff, cutoff, radius_order)
    radius_um = median_radius_um * np.exp(sigma * offset)
    weight *= np.exp(-offset**2 / 2)
    area = np.pi * (radius_um * 1e-6)**2
    n = np.interp(wavelength_um, WATER[:, 0], WATER[:, 1])
    k = np.interp(wavelength_um, WATER[:, 0], WATER[:, 2])
    optical = np.empty((2, len(wavelength_um)))
    for index, wavelength in enumerate(wavelength_um):
        q_ext, q_sca, _, _ = miepython.efficiencies(
            complex(n[index], -k[index]), 2 * radius_um, wavelength
        )
        optical[:, index] = np.array([q_ext, q_sca]) @ (area * weight / weight.sum())
    return optical


@dataclass(frozen=True)
class Band:
    wavelength: np.ndarray
    weight: np.ndarray
    extinction_ratio: np.ndarray
    albedo: np.ndarray


@lru_cache(maxsize=32)
def bands(radius_um=FOG["median_radius_um"][1],
          order=FIX["gauss_order_per_knot_interval"],
          radius_order=FIX["gauss_order_log_radius"]):
    reference = cross_sections([FOG["reference_um"]], radius_um, radius_order)[0, 0]
    result = []
    for bounds in BANDS:
        nodes, weight = band_nodes(bounds, order)
        ext, sca = cross_sections(nodes, radius_um, radius_order)
        result.append(Band(nodes, weight, ext / reference, sca / ext))
    return tuple(result)


def attenuation(band, path_m, burden, scale_m_inv):
    """Burdens must describe the mean along this specific ray segment."""
    path = np.asarray(path_m)
    burden = np.asarray(burden)
    if (not np.isfinite(path).all() or np.any(path < 0) or
            not np.isfinite(burden).all() or np.any((burden < 0) | (burden > 1)) or
            not np.isfinite(scale_m_inv) or scale_m_inv < 0):
        raise ValueError("invalid path, burden or scenario scale")
    tau = (path * burden * scale_m_inv)[..., None] * band.extinction_ratio
    if np.any(tau > FOG["max_spectral_tau"]):
        raise ValueError("outside thin-fog optical-depth scope")
    return np.exp(-tau), -np.expm1(-tau)


def thermal_surface(band, temperature_K, emissivity, reflected_K):
    return (emissivity * planck(band.wavelength, temperature_K),
            (1 - emissivity) * planck(band.wavelength, reflected_K))


def thermal_path_source(band, air_K, ambient_K):
    return ((1 - band.albedo) * planck(band.wavelength, air_K) +
            band.albedo * planck(band.wavelength, ambient_K))


def surface_observation(band, channel, surface, path, burden, scale):
    if channel < 3:
        emission = 0.
        reflection = surface["reflectance"] * RGB["illumination_W_m2_um"] / np.pi
        source = band.albedo * RGB["path_mean_W_m2_sr_um"]
    else:
        emission, reflection = thermal_surface(
            band, surface["temperature_K"], surface["emissivity"], LWIR["ambient_K"]
        )
        source = thermal_path_source(band, FOG["air_K"], LWIR["ambient_K"])
    transmission, interaction = attenuation(band, path, burden, scale)
    mean_transmission = np.clip(transmission @ band.weight / band.weight.sum(), 0, 1)
    return np.stack((mean_transmission,
                     (transmission * (emission + reflection)) @ band.weight,
                     (interaction * source) @ band.weight,
                     (transmission * (emission + reflection) + interaction * source)
                     @ (band.weight * band.wavelength)), axis=-1)


def geometry():
    w, h = FIX["grid_wh"]
    focal = w / (2 * np.tan(np.deg2rad(P["lwir"]["hfov_deg"]) / 2))
    camera = Camera(w, h, focal, focal, (w-1)/2, (h-1)/2, (0, 0, 0),
                    ((1, 0, 0), (0, 1, 0), (0, 0, 1)))
    surfaces = []
    for name, surface in FIX["surfaces"].items():
        z = surface["z_m"]
        rect = Rectangle(name, (np.subtract(surface["projected_xy_px"], (camera.cx, camera.cy))
                                * z / focal).tolist() + [z],
                         tuple(np.asarray(surface["projected_half_xy_px"]) * z / focal),
                         name, name == "target")
        surfaces.append((rect, rect.at(0)))
    return camera, surfaces


def first_hits(obstructed):
    camera, surfaces = geometry()
    if not obstructed:
        surfaces = [pair for pair in surfaces if pair[0].id != "foreground"]
    shape = (camera.height, camera.width)
    identity = np.empty(shape, dtype="U10")
    length = np.empty(shape)
    target = np.empty(shape, dtype=bool)
    for row, col in np.ndindex(shape):
        potential, first, distance = hits(camera, camera.ray(col, row), surfaces)
        identity[row, col] = first.id
        length[row, col] = distance
        target[row, col] = potential is not None
    return identity, length, target


def quantize(signal, low, high, bits):
    top = 2**bits - 1
    return np.rint(top * np.clip((signal - low) / (high - low), 0, 1)).astype(np.uint16)


def rgb_electrons(photon_moment, exposure_s=RGB["exposure_s"]):
    area = (P["rgb"]["pitch_um"] * 1e-6)**2
    solid_angle = np.pi / (4 * RGB["lens_f_number"]**2)
    return (photon_moment * 1e-6 / (Planck * c) * area * solid_angle * exposure_s
            * RGB["lens_throughput"] * P["rgb"]["qe_at_probe_fraction"])


def noisy_rgb(electrons, rng):
    return rng.poisson(electrons) + rng.normal(0, P["rgb"]["read_noise_e_rms"], electrons.shape)


def lwir_sigma(band):
    temp = P["lwir"]["netd_reference_K"]
    x = Planck * c / (band.wavelength * 1e-6 * Boltzmann * temp)
    derivative = planck(band.wavelength, temp) * (x / temp) / -np.expm1(-x)
    netd = (P["lwir"]["netd_f1_limit_K"] * P["lwir"]["f_number"]**2 /
            P["lwir"]["lens_throughput_nominal"])
    return netd * (derivative @ band.weight)


def render(obstructed, burden, rng, spectral=None, scale=FOG["beta550_per_burden_m_inv"][1]):
    if spectral is None:
        spectral = bands()
    ids, length, target = first_hits(obstructed)
    transfer = np.empty((*ids.shape, 4, 4))
    for name, surface in FIX["surfaces"].items():
        mask = ids == name
        for channel, band in enumerate(spectral):
            transfer[mask, channel] = surface_observation(
                band, channel, surface, length[mask], burden, scale
            )
    radiance = transfer[..., 1] + transfer[..., 2]
    electrons = rgb_electrons(transfer[..., :3, 3])
    thermal = radiance[..., 3]
    band = spectral[3]
    low, high = (band.weight @ planck(band.wavelength, t) for t in LWIR["radiance_window_K"])
    if rng is not None:
        electrons = noisy_rgb(electrons, rng)
        thermal = thermal + rng.normal(0, lwir_sigma(band), thermal.shape)
    codes = np.dstack((
        quantize(electrons, 0, P["rgb"]["saturation_e"], P["rgb"]["adc_bits"]),
        quantize(thermal, low, high, LWIR["code_bits"])
    ))
    return {"first": ids, "length": length, "target": target, "transfer": transfer,
            "radiance": radiance, "codes": codes}
