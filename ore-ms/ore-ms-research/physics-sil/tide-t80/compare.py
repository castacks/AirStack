"""Generate the controlled synthetic comparison as JSON on stdout."""

import json
import platform
from timeit import repeat

import numpy as np

from candidates import candidates
from model import Observation


def compare():
    point = Observation(3)
    lengths = (1, 10, 24, 64)
    average = Observation(3, "average", 10)
    issue = (point, Observation(17, "average", 8))
    noise = np.array([[0.06, 0.015], [0.015, 0.09]])
    values = [0.4, -0.25]
    horizons = (0, 2, 6, 18, 48)
    queries = [(time, ray) for time in horizons
               for ray in (Observation(3, "integral", 10), Observation(20, "integral", 10, -1))]
    results = {}
    for name, model in candidates().items():
        def forecast():
            return model.forecast(queries, model.condition(issue, values, noise))

        def cov(lag, first, second):
            return float(model.stationary_covariance(lag, [first], [second])[0, 0])

        prediction = forecast()
        metrics = {"point_variance": model.point_variance}
        for distance in (4, 8, 16, 24):
            metrics[f"spatial_covariance_{distance}m"] = cov(0, Observation(3 + distance), point)
        for length in lengths:
            ray = Observation(3, "integral", length)
            metrics[f"ray_variance_{length}m"] = cov(0, ray, ray)
        metrics["point_persistence_6s"] = cov(6, Observation(9), point) / cov(0, point, point)
        metrics["ray_average_persistence_6s"] = (
            cov(6, Observation(9, "average", 10), average) / cov(0, average, average))
        for (time, ray), variance in zip(queries, prediction.covariance.diagonal(), strict=True):
            metrics[f"conditional_variance_{time}s_ray{1 if ray.direction == 1 else 2}"] = float(variance)
        h, _ = model.operator(issue)
        results[name] = {
            "metrics": metrics,
            "mode_power": [model.zero_power, *model.positive_powers],
            "mode_rate_s_inv": [model.lambda0_s_inv, *model.rates],
            "mode_comoving_correlation_6s": np.exp(-6 * np.r_[model.lambda0_s_inv, model.rates]).tolist(),
            "mode_advected_covariance_6s": [[float(x.real), float(x.imag)] for x in
                np.r_[model.zero_power * np.exp(-6 * model.lambda0_s_inv),
                      np.array(model.positive_powers) * np.exp(-6 * (model.rates + 1j * model.k))]],
            "state_dimension": model.size,
            "minimum_forecast_eigenvalue": float(np.linalg.eigvalsh(prediction.covariance)[0]),
            "innovation_condition_number": float(np.linalg.cond(h @ model.prior().covariance @ h.T + noise)),
            "condition_and_forecast_us": min(repeat(forecast, number=80, repeat=3)) / 80 * 1e6,
        }
    effects = {}
    for key in results["C00"]["metrics"]:
        a, b, c, d = [results[name]["metrics"][key] for name in ("C00", "C10", "C01", "C11")]
        effects[key] = {"temporal_at_original": b - a, "spatial_at_constant": c - a,
                        "interaction": (d - c) - (b - a)}
    return {"scope": "synthetic mathematical verification", "python": platform.python_version(),
            "numpy": np.__version__, "latent_mean": 0, "period_m": 64, "velocity_m_s": 1,
            "beta_r1": 0.4, "issue_noise_covariance": noise.tolist(), "issue_values": values,
            "horizons_s": horizons, "arms": results, "effects": effects}


if __name__ == "__main__":
    print(json.dumps(compare(), indent=2, allow_nan=False))
