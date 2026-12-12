# T69-G10 production export and development pilot

12 December 2026 UTC · `ore-ms-orb-development` · 01844fa63.

**PILOT NUMERICALLY INVALID.** The single authorized development history completed 23,345 coupled steps to solver time 50 in 1 h 53 min 9 s. Numerical execution and export integrity passed. Sampling-window stationarity and the publisher's instantaneous resolution persistence criterion failed. The history is ineligible as a qualified development history. No confirmatory evidence or physical validation follows.

## Frozen procedure

The pinned publisher solver used 256³ FP64, velocity seed 670001, forcing seed 671235, scalar seed 7, spin-up to 30 and sampling through 50. The publisher computes kinetic energy by trapezoidal integration of the positive shell spectrum, one-component rms velocity as sqrt(2K/3), and integral scale as π/(2 u_rms²) times the trapezoidal integral of E(k)/k. Its exporter takes a separately supplied, fixed turnover reference. The exact original reference for this case was unavailable. The run evaluated the publisher's L_int/u_rms at the first integrated state at or after spin-up and froze it for the sampling window. At t = 30.001745167939923 the reference was 1.8019172680387967 and the 0.05-turnover cadence was 0.09009586340193984 solver units.

The run-local overlay retains the publisher integrator and exports FP32 velocity, pressure and scalar with spatial order (z,y,x). Each opportunity uses the first crossed integration state. The ledger records accepted and rejected opportunities separately from the per-step diagnostic cursor. The terminal full-state checkpoint is evidence. Resume was disabled. The bounded native CUDA fixture used seed 919001, ran 180 steps to 0.38 and verified six native frames, the reference calculation and the terminal cursor. An independent axis check returned relative divergence 5.04e-7 using (z,y,x) and 0.503 after swapping x and z.

The production manifest and scripts are retained here for reproducibility. Build the overlay from the verified publisher source with `python3 build_export.py PUBLISHER_DIR NEW_OVERLAY_DIR`. The source tree must come from the publisher archive pinned below. Check execution and allocation approval separately before using this procedure. The numerical gates and resource limits remain as recorded in the manifest.

## Results

| Gate | Observed result |
|---|---|
| Equation residuals | D1–D4 passed. D2 residual 1.0794e-4, D3 ratio 3.98865, D4 Poisson and pressure-gradient residuals 1.6376e-16 and 2.2673e-16. |
| Stationarity | Maximum five-unit block deviations of 19.14% for kinetic energy and 60.84% for scalar variance exceeded the 10% limit. |
| Balance | Integrated relative errors of 0.0328% for kinetic energy and 0.000180% for scalar half-variance passed. |
| Resolution | 79.84% of sampling steps met both instantaneous resolution thresholds, below the 95% requirement. Minimum k_maxη was 1.48069. A2 passed at 99.852%, and A4 had zero upticks. |
| Export | 222 opportunities, 182 accepted and 40 rejected. The independent audit verified timestamps, cursor continuity, payloads and terminal state. |

Isaac remained stopped after the [G5–G7 lifecycle handoff](../T69_G5_LIFECYCLE.md). The run used one GPU on OSMO workflow `airstack-dev-368`, with a six-hour attempt limit and eight-hour overall limit. No second history ran.

## Evidence identifiers

| Artifact | SHA-256 |
|---|---|
| Publisher archive | `68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80` |
| Production manifest | `1d15ec7e9f1c0a71d57b33cea095f5f7a2146a79e12572b1bd8d773db38dc022` |
| Native qualification audit | `6aa940fa8f155c58b437929ae57894e7d21fff3582f7d9537d54335b2202ce7d` |
| Production diagnostic ledger | `4bb673ff77b5158d62b94cc2daf51060968e994bc12f89002aa2b874fdedb487` |
| Terminal checkpoint | `de81349731bdd9169234c259078998c06ac5e72e6f4807f99fae72ea5e80b8cc` |
| 220-artifact checksum index | `446003724e9e2e79a138ec287d19bb93c89d831435e970325fd615fef56499a8` |

At closeout the raw evidence occupied 59 GiB in the private OSMO workspace under `/osmo/run/workspace/t69-g7-dns-0Lv5fV00/pilot-670001`. Retention beyond workflow expiration was unverified. Raw outputs and checkpoints are outside Git.
