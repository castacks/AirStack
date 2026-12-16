"""Run the fixed T87 checks and emit compact, deterministic numerical evidence."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import miepython
import numpy as np
from scipy.integrate import quad
from scipy.special import spherical_jn, spherical_yn

import observation as o

REGIMES = (("clear", False, 0.), ("fog", False, 0.5),
           ("solid", True, 0.), ("fog_solid", True, 0.5))


def direct_mie(m, x):
    """Independent direct Bessel series, used at moderate size parameter only."""
    n = np.arange(1, math.ceil(x + 4 * x**(1/3) + 4) + 1)
    j, dj = spherical_jn(n, x), spherical_jn(n, x, derivative=True)
    y, dy = spherical_yn(n, x), spherical_yn(n, x, derivative=True)
    p, dp = x*j, j+x*dj
    f, df = x*(j+1j*y), j+1j*y+x*(dj+1j*dy)
    mx = m*x
    j = spherical_jn(n, mx)
    q, dq = mx*j, j+mx*spherical_jn(n, mx, derivative=True)
    a = (m*q*dp-p*dq) / (m*q*df-f*dq)
    b = (q*dp-m*p*dq) / (q*df-m*f*dq)
    return np.array([np.sum((2*n+1)*(a+b).real),
                     np.sum((2*n+1)*(abs(a)**2+abs(b)**2))]) * 2/x**2


def record(checks, number, condition, **metrics):
    if not condition:
        raise AssertionError((number, metrics))
    checks[str(number)] = {"status": "PASS", **metrics}


def analytical_planck(um, kelvin):
    # Second radiation constant in um K and first radiance constant in W um^4 / (m² sr).
    return 1.1910429723971884e8 / (um**5 * math.expm1(14387.768775039337 / (um*kelvin)))


def percentile(values):
    return np.quantile(values, [0.05, 0.5, 0.95], axis=0).tolist()


def verification():
    checks = {}
    assert hashlib.sha256((o.HERE / "water.csv").read_bytes()).hexdigest() == o.FOG["water_subset_sha256"]
    bands = o.bands()
    inputs = [(name, solid, b) for name, solid, b in REGIMES]
    assert inputs[1][2] == inputs[3][2] == o.FOG["nominal_burden"]
    frames = {name: o.render(solid, b, None) for name, solid, b in inputs}

    direct, path = (frames["clear"]["transfer"][..., i] for i in (1, 2))
    clear_reference = np.zeros_like(direct)
    for name, surface in o.FIX["surfaces"].items():
        mask = frames["clear"]["first"] == name
        irradiance = o.RGB["illumination_W_m2_um"]
        clear_reference[mask, :3] = surface["reflectance"] * irradiance / math.pi * np.diff(o.BANDS[:3])[:, 0]
        clear_reference[mask, 3] = quad(
            lambda um: (surface["emissivity"] * analytical_planck(um, surface["temperature_K"]) +
                        (1 - surface["emissivity"]) * analytical_planck(um, o.LWIR["ambient_K"])),
            *o.BANDS[3], epsabs=1e-10
        )[0]
    clear_error = float(np.max(abs(direct - clear_reference)))
    record(checks, 1, clear_error < 1e-10 and np.max(abs(path)) == 0,
           max_abs_radiance_error_W_m2_sr=clear_error)

    direct_transmission = np.stack([f["transfer"][..., 0] for f in frames.values()])
    record(checks, 2, np.min(direct_transmission) >= 0 and np.max(direct_transmission) <= 1,
           min=float(direct_transmission.min()), max=float(direct_transmission.max()))
    for band in bands:
        samples, _ = o.attenuation(band, 10, np.linspace(0, 1, 9), 0.024)
        assert np.all(np.diff(samples, axis=0) < 0)
    record(checks, 3, True, n_burdens=9, quantity="spectral direct transmittance")

    flat_error = max(abs(2.3 * band.weight.sum() - 2.3*(hi-lo))
                     for band, (lo, hi) in zip(bands, o.BANDS))
    record(checks, 4, flat_error < 1e-13, flat_spectral_radiance_integral_error=float(flat_error),
           unit="W m^-2 sr^-1")

    wavelengths = (8, 9.75, 11, 14)
    temperatures = (280, 303.15, 330)
    planck_error = max(abs(o.planck(w, t) / analytical_planck(w, t) - 1)
                       for w in wavelengths for t in temperatures)
    record(checks, 5, planck_error < 1e-12 and np.all(o.planck(11, np.array(temperatures))[1:]
                                                  > o.planck(11, np.array(temperatures))[:-1]),
           max_relative_error=float(planck_error))

    band = bands[3]
    surface = o.FIX["surfaces"]["target"]
    emission, reflection = o.thermal_surface(band, surface["temperature_K"],
                                              surface["emissivity"], o.LWIR["ambient_K"])
    expected_emission = quad(lambda w: surface["emissivity"] *
                             analytical_planck(w, surface["temperature_K"]), 8, 14)[0]
    expected_reflection = quad(lambda w: (1-surface["emissivity"]) *
                               analytical_planck(w, o.LWIR["ambient_K"]), 8, 14)[0]
    surface_error = max(abs(emission @ band.weight - expected_emission),
                        abs(reflection @ band.weight - expected_reflection))
    record(checks, 6, surface_error < 1e-10, max_component_error_W_m2_sr=float(surface_error))

    rows, cols = np.indices((25, 33))
    target_truth = (rows >= 9) & (rows <= 15) & (cols >= 12) & (cols <= 20)
    foreground_truth = (rows >= 8) & (rows <= 16) & (cols >= 12) & (cols <= 16)
    blocked = target_truth & foreground_truth
    for name in ("solid", "fog_solid"):
        assert np.all(frames[name]["first"][blocked] == "foreground")
    record(checks, 7, np.all(frames["fog_solid"]["transfer"][blocked, 0, 0]
                             > frames["fog"]["transfer"][blocked, 0, 0]),
           replaced_target_rays=int(blocked.sum()))
    focal_ref = 16.5 / math.tan(math.pi/20)
    slant = np.sqrt(1 + ((cols-16)/focal_ref)**2 + ((rows-12)/focal_ref)**2)
    max_range_error = 0.
    for name, solid, _ in inputs:
        f = frames[name]
        plane_z = np.where(target_truth, 10, 12)
        if solid:
            plane_z[foreground_truth] = 4
        max_range_error = max(max_range_error, abs(f["length"]-slant*plane_z).max())
    record(checks, 8, max_range_error < 1e-12, max_slant_range_error_m=float(max_range_error))
    visible = target_truth & ~foreground_truth
    record(checks, 9, np.array_equal(frames["fog_solid"]["first"] == "target", visible)
           and np.array_equal(frames["fog_solid"]["target"], target_truth),
           potential=int(target_truth.sum()), visible=int(visible.sum()))

    mie_error = max(np.max(abs(direct_mie(m, x) - miepython.efficiencies_mx(m, x)[:2]))
                    for m, x in ((1.335+1e-9j, 38.), (1.17+0.09j, 2.4), (1.11+0.2j, 3.)))
    assert all(np.all((b.albedo >= 0) & (b.albedo <= 1) & (b.extinction_ratio > 0)) for b in bands)
    record(checks, 10, mie_error < 1e-7 and
           np.allclose(frames["clear"]["radiance"][12, 16, :3] /
                       np.diff(o.BANDS[:3])[:, 0], clear_reference[12, 16, 0] / 0.08),
           mie_crosscheck_max_abs_efficiency_error=float(mie_error))

    rng = np.random.default_rng(8711)
    expected_var = np.array([o.P["rgb"]["read_noise_e_rms"]**2,
                             1000+o.P["rgb"]["read_noise_e_rms"]**2])
    draws = o.noisy_rgb(np.broadcast_to([0, 1000], (100000, 2)), rng)
    var_ratio = draws.var(axis=0) / expected_var
    delta = 0.002
    slope = lambda t: quad(lambda w: analytical_planck(w, t), 8, 14)[0]
    netd = o.P["lwir"]["netd_f1_limit_K"] / o.P["lwir"]["lens_throughput_nominal"]
    ref_sigma = netd * (slope(303.15+delta) - slope(303.15-delta))/(2*delta)
    thermal_sigma_ratio = rng.normal(0, o.lwir_sigma(band), size=100000).std() / ref_sigma
    expo_ratio = (o.rgb_electrons(np.ones(3), 0.008) / o.rgb_electrons(np.ones(3), 0.004))
    record(checks, 11, np.max(abs(var_ratio-1)) < .02 and abs(thermal_sigma_ratio-1) < .02
           and abs(o.lwir_sigma(band)/ref_sigma-1) < 1e-7 and np.all(expo_ratio == 2),
           rgb_variance_ratios=var_ratio.tolist(), lwir_sigma_W_m2_sr=o.lwir_sigma(band),
           lwir_sample_sigma_ratio=float(thermal_sigma_ratio))

    rails = [o.quantize(np.array([-1, 0, .5, 1, 2]), 0, 1, bits).tolist() for bits in (12, 14)]
    record(checks, 12, rails == [[0, 0, 2048, 4095, 4095], [0, 0, 8192, 16383, 16383]],
           example_codes=rails)

    # In thermal equilibrium both prescribed source terms equal the boundary Planck spectrum.
    t, interaction = o.attenuation(band, 10, 0.5, 0.024)
    absolute = o.planck(band.wavelength, 303.15)
    equilibrium_error = np.max(abs(t*absolute + interaction *
                                   o.thermal_path_source(band, 303.15, 303.15) - absolute))
    # Independent thin-slab source integration for a foreground ray.
    scalar = o.Band(np.array([11.]), np.array([1.]), np.array([1.2]), np.array([0.4]))
    ext = .024 * .5 * 1.2
    s = o.FIX["surfaces"]["foreground"]
    incident = (s["emissivity"] * analytical_planck(11, s["temperature_K"]) +
                (1-s["emissivity"]) * analytical_planck(11, 303.15))
    source = .6 * analytical_planck(11, 298.15) + .4 * analytical_planck(11, 303.15)
    expected = incident * math.exp(-4*ext) + quad(lambda x: ext*source*math.exp(-x*ext), 0, 4)[0]
    calc = o.surface_observation(scalar, 3, s, 4, .5, .024)
    record(checks, 13, equilibrium_error < 1e-12 and abs(calc[1]+calc[2]-expected) < 1e-12,
           equilibrium_error_W_m2_sr_um=float(equilibrium_error),
           slab_error_W_m2_sr=float(abs(calc[1]+calc[2]-expected)))

    worst_integration = worst_transmission = 0.
    for radius in o.FOG["median_radius_um"]:
        coarse, fine = o.bands(radius), o.bands(radius, 20, 192)
        for scale in o.FOG["beta550_per_burden_m_inv"]:
            for name, solid, b in inputs[1:]:
                standard = o.render(solid, b, None, coarse, scale)
                reference = o.render(solid, b, None, fine, scale)
                worst_integration = max(worst_integration, np.max(
                    abs(standard["radiance"] / reference["radiance"] - 1)))
                worst_transmission = max(worst_transmission, np.max(
                    abs(standard["transfer"][..., 0] - reference["transfer"][..., 0])))
    record(checks, 14, worst_integration < 3e-4 and worst_transmission < 3e-4,
           max_relative_radiance_difference=float(worst_integration),
           max_abs_transmittance_difference=float(worst_transmission),
           quadrature_reference_orders=[20, 192])

    hashes = []
    for _ in range(2):
        rng = np.random.default_rng(o.FIX["seed"])
        hashes.append([hashlib.sha256(o.render(solid, b, rng)["codes"].tobytes()).hexdigest()
                       for _, solid, b in inputs])
    record(checks, 15, hashes[0] == hashes[1], seed=o.FIX["seed"], code_sha256=hashes[0])
    return frames, checks


def summarize(frames):
    evidence = {}
    for name, frame in frames.items():
        foreground_sample = (12, 16)
        target_sample = (12, 18)
        background_sample = (12, 22)
        evidence[name] = {
            "visible_rays": int((frame["first"] == "target").sum()),
            "sample_first_hit": str(frame["first"][foreground_sample]),
            "sample_range_m": float(frame["length"][foreground_sample]),
            "sample_direct_transmission": frame["transfer"][foreground_sample][..., 0].tolist(),
            "sample_direct_W_m2_sr": frame["transfer"][foreground_sample][..., 1].tolist(),
            "sample_path_W_m2_sr": frame["transfer"][foreground_sample][..., 2].tolist(),
            "sample_codes": frame["codes"][foreground_sample].tolist(),
            "visible_target_minus_background_W_m2_sr": (
                frame["radiance"][target_sample] - frame["radiance"][background_sample]).tolist(),
        }

    # M08 provides one 10 m ray integral proxy. No shorter paths or pixel joins are inferred.
    forecast = o.RESEARCH / "m10/forecast-consumer/fixtures/m08-forecast.csv"
    with forecast.open() as file:
        row, = csv.DictReader(file)
    burden = np.array(json.loads(row["burden_samples"]))
    assert len(burden) == 128 and row["status"] == "conditioned" and row["horizon_s"] == "2"
    sensitivity = []
    for radius in o.FOG["median_radius_um"]:
        for scale in o.FOG["beta550_per_burden_m_inv"]:
            target = o.FIX["surfaces"]["target"]
            components = np.stack([
                o.surface_observation(band, channel, target, 10, burden, scale)
                for channel, band in enumerate(o.bands(radius))
            ], axis=1)
            sensitivity.append({
                "radius_um": radius,
                "beta550_per_burden_m_inv": scale,
                "band_direct_transmission_p05_p50_p95": percentile(components[..., 0]),
                "target_radiance_W_m2_sr_p05_p50_p95": percentile(components[..., 1:3].sum(axis=-1)),
            })
    return evidence, {"source": str(forecast.relative_to(o.RESEARCH)),
                      "sha256": hashlib.sha256(forecast.read_bytes()).hexdigest(),
                      "row": {key: value for key, value in row.items() if key != "burden_samples"},
                      "support_m": 10, "burden_p05_p50_p95": percentile(burden),
                      "sensitivity": sensitivity}


def plot(frames, output):
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 4, figsize=(10, 4), layout="constrained")
    for col, (name, f) in enumerate(frames.items()):
        axes[0, col].imshow(f["codes"][..., :3] / 650, interpolation="nearest")
        image = axes[1, col].imshow(f["radiance"][..., 3], cmap="inferno", vmin=50, vmax=70,
                                    interpolation="nearest")
        axes[0, col].set_title(name.replace("_", " + "))
        for ax in axes[:, col]:
            ax.set_xticks([])
            ax.set_yticks([])
    axes[0, 0].set_ylabel("RGB codes / 650")
    axes[1, 0].set_ylabel("LWIR")
    fig.colorbar(image, ax=axes[1, :], label="W m⁻² sr⁻¹", location="right", shrink=.8)
    fig.savefig(output / "four-regimes.png", dpi=130)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(7, 3.5), layout="constrained")
    for radius in o.FOG["median_radius_um"]:
        spectral = o.bands(radius)
        for band in (spectral[2], spectral[1], spectral[0], spectral[3]):
            ax.plot(band.wavelength, band.extinction_ratio,
                    label=f"{radius:g} µm median radius" if band is spectral[2] else None,
                    color=f"C{o.FOG['median_radius_um'].index(radius)}")
    ax.set(xscale="log", xlabel="Wavelength (µm)", ylabel="Extinction / extinction at 0.55 µm")
    ax.legend()
    fig.savefig(output / "spectral-extinction.png", dpi=140)
    plt.close(fig)


def main(output):
    output.mkdir(exist_ok=True)
    frames, checks = verification()
    regimes, forecast = summarize(frames)
    payload = {"schema": "ore-ms.t87.evidence.v1", "channel_order": list(o.CHANNELS),
               "checks": checks, "regimes": regimes, "forecast_sensitivity": forecast}
    (output / "evidence.json").write_text(json.dumps(payload, indent=2, allow_nan=False) + "\n")
    plot(frames, output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
