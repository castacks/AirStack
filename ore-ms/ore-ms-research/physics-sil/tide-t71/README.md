# T71 independent TIDE development pilot

**NUMERICALLY INVALID UNDER THE LOCKED T71 CRITERIA.** One history reached solver time 60 in 26,760 steps and exited normally after 2 h 6 min 56 s. The resolution correction, equations, integrated balances and gap-free export passed. Both unchanged stationarity criteria failed. This history is retained as development evidence and is ineligible for model-evaluation or uniform-cadence forecast scoring. [T70 preregistration and rationale](../tide-diagnosis/README.md)

## Authority, execution and export

The PD authorized one conditional execution on the existing `airstack-dev-368` allocation. OSMO reported one GPU and a 24-hour execution timeout from 17:25 UTC on December 12, 2026. The launch and terminal receipts were 22:15:02 UTC on December 12 and 00:21:58 UTC on December 13. Free VRAM at launch was 48,401 MiB on `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`. No guard tripped. The solver stopped at time 60 with no continuation. Isaac was left stopped.

The verified publisher archive SHA-256 is `68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80`. The frozen 256³ FP64 run used ν = κ = 0.0024, Sc = 1, OU variance 0.0725 and τ = 2.0, seeds 670002 / 671236 / 7 and a 40–60 sampling window. The only numerical configuration change from the publisher scalar case was equal viscosity and diffusivity. The [run-local overlay](build.py) reused the qualified T69 integrator and exporter and added checkpoint, event and resource evidence. It did not modify the verified source tree. The [manifest template](manifest.json) was enriched at launch with the exact source, runtime and provenance hashes. Launch manifest SHA-256 is `826d91158cd9c5d8e059d2ea0e5eacc5da4ea5acb1080b2c5a68acd387b7c531`.

Prelaunch checks verified a physically allocated 110 GB private scratch reservation and 823.70 GB available on Box. With a planning turnover of 1.5, 267 opportunities at 336,000,000 bytes each plus 10 GB overhead would require 99.712 GB. The measured T69 serialized frame size was 335,546,401 bytes. The launch template and enriched manifest both passed Box upload and byte-for-byte read-back. The qualified runtime used its 55% allocator cap. The six-hour attempt was the active ceiling inside the eight-hour overall budget and the earlier workflow and preservation limits.

The first native state at or after 40 was at 40.000400880939516. Publisher spectral L_int = 1.1999201044 and u_rms = 0.5450165412 gave frozen T_L = 2.2016214439. The 0.05 T_L target spacing was 0.1100810722 solver units. The measured budget was 71.152 GB for 182 targets plus overhead, within the scratch reservation, 760.18 GB of then-free Box space and remaining compute time. Every target was admitted. Native first-crossing lateness was at most 0.002256 solver units, and the maximum realized frame interval was 0.112128. The independent audit verified timestamps, contiguous diagnostics, slot and file counters, frame shapes and payload hashes. Retain actual timestamps even with no missing targets.

## Independent acceptance

| Gate | Result |
|---|---|
| D1–D4 | Pass. D1 ratio 3.28e-30, D2 residual 8.60e-5, D3 ratio 3.98888, and D4 pressure residuals 1.62e-16 and 1.84e-16. Maximum native relative divergence was 1.13e-14. |
| Resolution | Pass. 100% of sampling steps reached k_maxη and k_maxη_B ≥1.5. Minimum was 1.694378, a +0.194378 margin. A2 was 99.9373% and A4 had zero upticks. |
| Reynolds number | Native per-step sampling median 99.50 with p05–p95 90.97–112.28 and range 89.49–114.36. Full-history median 98.45 with p05–p95 64.42–114.34. The publisher shell-spectrum summary was 81.86. As in T70, the native diagnostic uses (2K/3)√[15/(νε)], distinct from the shell-averaged publisher estimator. |
| K stationarity | Fail. Block means 0.5703, 0.5311, 0.4784 and 0.5585. Deviations from the window mean were +6.68%, −0.66%, −10.50% and +4.48%. The limit is 10%. |
| Scalar half-variance stationarity | Fail. Block means 2.1825, 1.6436, 2.0451 and 3.6485. Deviations were −8.29%, −30.94%, −14.07% and +53.30%. The limit is 10%. |
| Integrated K balance | Pass. Source 1.533831, dissipation 1.566243, change −0.031541. Relative error 0.02809%. |
| Integrated scalar half-variance balance | Pass. Source 15.500758, diffusion 13.705786, change +1.794935. Relative error 0.0001244%. |
| Export and state integrity | Pass. 182 targets, 182 admissions, zero rejects or missing frames. Every frame had five FP32 channels in spatial (z,y,x) order. The terminal checkpoint's manifest, ledger prefix, timestep, tensor/RNG hashes and counters verified. |

The four blocks are fixed five-unit intervals on [40,60]. Sampling K had a positive-lobe integral correlation time of 2.19 solver units and scalar half-variance 2.68, giving heuristic effective counts of 4.6 and 3.7. Fixed 1–3 T_L cutoffs gave 1.57–2.15 and 1.87–2.65 respectively. Circular 4 T_L block-bootstrap 90% ranges were 0.95–2.71 and 0.93–2.37. Those ranges describe sensitivity in a single short, serially dependent realization. They have no calibrated coverage if the signal is nonstationary. Detrended times were 2.04 and 2.43. The scalar increase is observed and dynamically accounted for: mean production exceeded diffusion by about 0.251 in 50–55 and 0.183 in 55–60. K's fall and recovery are consistent with low-frequency variability. The coherent scalar growth may include incomplete equilibration or a low-frequency excursion. The effective sample size, single trajectory and cutoff sensitivity cannot establish persistent transient drift or asymptotic stationarity. Neither interpretation changes the failure under the locked rule.

## Checkpoint and provenance

Terminal SHA-256 is `02b4fbd2fd6486fc33909950310c84313bcf4b0613f8d2c05fe6b953142d69c3`. Native ledger SHA-256 is `b639a4b6981c9f0ab6e8c0ac95559ced64d48bb3c1dbb19f76b77cacc8e5c106`. The 947,328,213-byte checkpoint contains lossless complex128 velocity, scalar and OU spectral state, CPU/CUDA/OU NumPy and Python RNGs, terminal step size, CFL/controller and integrator state, numerical configuration, the exact manifest and initial-state provenance via the hashed ledger, export schedule, and diagnostic cursors and accumulators. Scratch FFT and exponential caches can be regenerated. On the bounded 256³ fixture, one step after restore in a fresh process agreed bit for bit with the in-process reference for velocity, tracer, OU field and OU RNG. That probe used a fixture seed and ended well below solver time 1. It did not advance the production history beyond 60. The production checkpoint was independently reloaded and verified without advancing it.

[Checkpoint verifier](checkpoint.py) · [Scientific summary](summary.py) · [Archive verifier](preserve.sh)

## Durable preservation

[Box project archive](https://app.box.com/folder/446736911841) contains the full raw run, checkpoint, all frames and scheduled opportunities, solver and audit outputs, provenance, telemetry and checksum index. The raw run has 231 objects and 62,569,173,534 bytes. All 230 indexed files matched SHA-256 when streamed back from Box. The index itself matched byte for byte. Index SHA-256 is `d2bfd03b29dc4d917a9f73604778021275529bc194e6a80b6c85d336431f981e`. Read-back receipt SHA-256 is `6b58e3466c2a38def25998a263547881b9ba35775ad206915c885631a1dee2dc`.

Three small files hit Box rate limits on the first read-back and then matched in a serial retry. The tracked read-back helper now limits the parallelism and API request rate. The archive retains the implementation used during execution. Verification completed on December 13 at 00:52:12 UTC. OSMO originals were retained. Box retention policy and another user's restore rights were not independently confirmed.

## Consequence for M05–M08

The correction removed the realized resolution-driven gaps while retaining the forcing settings and the scalar Schmidt number. The two development runs use different velocity and forcing seeds and cannot attribute all observed changes to viscosity. T71 remains useful for diagnostic engineering of spatial covariance, scalar intermittency, cadence and file transport. Its window is ineligible for stationary concentration-conditioned transitions, independent M08 scoring, or validating the ten-meter ray forecast. Changing ν and κ can alter small-scale covariance and ray-integral variability even at fixed Sc. No physical concentration, clock, length or RGB/LWIR extinction calibration follows. Independent evaluation, optical experiments, and any continuation beyond t=60 require separate authorization and a prospectively frozen protocol.
