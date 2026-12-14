"""Audit T74 receipt with direct reconstructed-line, aggregation and decision checks."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("receipt", type=Path)
    args = parser.parse_args()
    receipt = json.loads(args.receipt.read_text())
    times = np.array(receipt["frame_energy"]["t"])
    assert len(times) == receipt["frames"] == 182
    rng = np.random.default_rng(7202)
    rng.integers(256, size=(3, 2048))
    z, y, x = rng.integers(256, size=(256, 3)).T
    # Read just the declared holdout frames and reconstruct direct observables.
    indices = np.flatnonzero(times >= 45)
    lines = np.stack([
        torch.load(args.run / f"frames/frame{i:03d}.pt", mmap=True, weights_only=True,
                   map_location="cpu")["theta"][z, y, :].numpy().astype("float64")
        for i in indices
    ])
    point = lines[:, np.arange(len(z)), x]
    path = sum(lines[:, np.arange(len(z)), (x+j) % 256] for j in range(16))/16
    holdout = receipt["cohorts"]["holdout"]
    for shift, measured in zip(receipt["shifts"], holdout["spatial_dns"], strict=True):
        shifted = np.roll(lines, shift, axis=-1)
        direct = np.corrcoef(lines.ravel(), shifted.ravel())[0, 1]
        np.testing.assert_allclose(direct, measured, atol=1e-12)
    for row in holdout["temporal"]:
        lag = row["lag"]
        assert row["pairs"] == len(indices)-lag
        delta = times[indices[lag:]]-times[indices[:-lag]]
        np.testing.assert_allclose(row["delta_t"], [min(delta), delta.mean(), max(delta)])
        direct = [np.corrcoef(signal[:-lag].ravel(), signal[lag:].ravel())[0, 1]
                  for signal in (point, path)]
        np.testing.assert_allclose(row["rho"], direct, atol=1e-12)
        np.testing.assert_allclose(row["aggregation"], direct[1]-direct[0], atol=1e-12)
    primary = receipt["summaries"]["holdout"]
    for name in ("S", "ST"):
        paired = holdout["temporal"][:3]
        scores = [abs(v-w) for row in paired for v, w in zip(row["band"], row[name]["band"])]
        np.testing.assert_allclose(np.mean(scores), primary[name][0], atol=1e-12)
    tau = receipt["tau"]
    assert tau["S"][0] == tau["S"][1]
    assert len(receipt["block_metrics"]) == 7
    print("182 native timestamps, direct spatial/temporal correlations, and primary error summaries verified")


if __name__ == "__main__":
    torch.set_num_threads(2)
    main()
