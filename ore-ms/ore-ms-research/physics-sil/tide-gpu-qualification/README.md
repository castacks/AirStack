# M11-SIL-T68 GPU qualification and DNS pilot readiness

10 December 2026 UTC · predecessor 141392999 · ORE-MS-EXP-PER-001 · verification lock 18f1640b7.

**GPU PARTIALLY QUALIFIED.** The RTX PRO 5000 Blackwell ran all 23 selected publisher CUDA tests, 24 coupled 256³ FP64 steps and exact bounded full-state restart. Synchronized median stepping was **0.327 s per step** under measured shared use. The remaining entry gates are a reserved multi-hour allocation and a dry run of the production native-time output schedule. The restart fixture qualifies its four-step test cursor. An uninterrupted run is the initial eligible pilot mode until the native-time output and restart workflow is qualified. Separate PD authorization is required, and zero production or confirmatory histories were generated. [T69 entry gates](PILOT_ENTRY.md) · [Independent audit](independent-audit.json)

## Runtime and numerical evidence

The unchanged T67 source archive and all extracted members were verified. The isolated Python 3.12.3 environment used Torch **2.7.1+cu128**, CUDA runtime **12.8.57**, cuFFT **11.3.3.41**, NumPy 2.3.5, PyYAML 6.0.2, pytest 8.4.2 and psutil 7.1.3. The wheel lock lists all 33 exact versions and hashes. The observed card advertised compute capability 12.0, driver 580.126.20, 48,935 MiB visible and 44,766 MiB free before the successful run. The runtime advertised sm_120 and a complex128 CUDA FFT ran with maximum FP64 round-trip error about 1.0×10⁻¹⁵. [CUDA wheel lock](requirements-cuda.txt) · [Publisher configuration and provenance](../tide-solver-reproduction/README.md)

| Check | Measured result |
|---|---|
| Publisher CUDA suite | 23 passed, zero skipped. Coverage includes divergence and spectral operators, Parseval and dissipation, velocity integrations and OU forcing, pressure, scalar variance and decay, Batchelor gate, and scalar Strang convergence. |
| Matched CPU/GPU numerical fixture | Same 32³ initial u and θ tensors, FP64, eight 0.005-unit steps and forcing disabled on both arms to isolate numerical arithmetic. Relative velocity and scalar errors were 7.40×10⁻¹⁷ and 2.24×10⁻¹⁶, both below the 2×10⁻¹¹ lock. |
| Native configuration and same-seed CPU comparison | T67 and T68 used the unchanged publisher 256³ numerical configuration apart from CPU versus CUDA and the verification duration. At the comparable third step, relative GPU/CPU differences were 4.17×10⁻⁶ in kinetic energy, 1.39×10⁻⁶ in dissipation and zero in elapsed time. Injection differed by 0.00111 in solver units, within the 0.003 fixture tolerance. Scalar and forcing use native device RNGs, so those realizations and their bytes are device-specific. This comparison bounds startup behavior on the prescribed seed and interval. |
| Full-grid trajectory | 24 steps reached 0.05118 solver-time units, with dt 0.002128–0.002149 and relative spectral divergence below 8×10⁻¹⁶. First/final kinetic energy was 0.73492/0.73295 and dissipation 0.039226/0.039432. First/final scalar variance was 0.002784/0.001983 and scalar dissipation 0.08791/0.01630. The instantaneous k_maxη and k_maxη_B were about 1.940 and 1.938 at first/final step. All six engineering output opportunities passed the 1.5 resolution check; only the terminal frame was persisted in each branch. Initial transients leave long-run stationarity and closure unresolved. |

The test used a 55% allocator cap and deterministic warn-only mode. The publisher's CUDA weighted bincount reported a nondeterministic implementation during velocity initialization. The bounded same-device checkpoint comparison was exact after full state was loaded. That outcome does not imply byte-identical fresh starts on other devices or builds.

The first full-grid attempt reached step 24 and wrote a checkpoint and terminal frame. Reload refused the PyTorch TorchVersion object that appeared in metadata. The retry serialized the same version as a plain string and retained weights-only loading. Equations, test roster, timing scope and restart criteria were unchanged. The failed log and artifacts remain in the evidence manifest. [Raw evidence hashes](evidence.sha256)

## Restart and output integrity

At step 16 the test wrote a 0.947 GB checkpoint holding u, θ, the OU field and RNG, CPU and device RNG state, clock, step, CFL inputs and last injection. The runtime, configuration identifier and cold-start hashes identify ancestry. The integrating-factor caches are derived from dt and rebuilt by the publisher routines. The output cursor holds the next event, seen, admitted and rejected counts.

The uninterrupted and restored branches independently completed eight steps. Their final states, RNG, clock and cursors agreed exactly. Both FP32 terminal u/pressure/θ files were identical byte for byte. An independent CUDA replay loaded the same checkpoint and reproduced the terminal tensors using fresh FFT output buffers. The audit also checked frame sizes/layout, reconstructed a scalar second moment from the stored output, and verified on-disk hashes. The built-in publisher velocity-only restart is still inappropriate for coupled continuation. The tested wrapper kept its own deliberately bounded step cadence rather than claiming the native production schedule.

## Shared-device performance and projections

Initialization took **1.80 s**. The first four steps were 0.322–0.327 s. After those steps, 20 time samples gave p10/median/p90/p95/max of **0.325/0.327/0.332/0.332/0.332 s**. The timer synchronizes before starting a CUDA event pair, then waits for the end event before taking host elapsed time. It excludes downstream diagnostics and I/O. The CUDA allocator peaked at **6.69 GiB allocated** and **7.09 GiB reserved**. Device telemetry at 250 ms had utilization 12%/23%/100% minimum/median/maximum across 92 samples, including idle and I/O periods. Isaac Sim remained present in both process snapshots with 3,590 MiB reported. Device counters combine the workloads, so they do not give an isolated sharing penalty or a reservation guarantee.

| Startup-baseline extrapolation | Spin-up to 30 units | One 50-unit history |
|---|---:|---:|
| Measured median step time and dt≈0.00213 | ~1.28 GPU-hours | ~2.13 GPU-hours |
| p95 step time and dt=0.001 | ~2.77 GPU-hours | ~4.61 GPU-hours |
| Median step time and dt=0.003 | ~0.91 GPU-hours | ~1.51 GPU-hours |

These are stepping-only extrapolations. Full trajectories may have different timesteps, contention, diagnostic I/O and resolution. Raw frame materialization plus fsync took about **0.70–0.76 s** for 0.336 GB. Checkpoint fsync took 1.57 s for 0.947 GB, before state materialization and hashing; measured reload plus restore took 2.40 s. A 20-unit sampling window with an illustrative 0.103-unit spacing yields about 195 candidate outputs. At 100%, 50% and 25% retention it gives about 65.4/32.9/16.4 GB of raw frames and roughly 140/70/35 s of measured frame-write work if I/O scales. Two full-state records add about 1.9 GB. Resolve the actual turnover cadence, disk reserve and rejection policy before a pilot. Rejected outputs still incur trajectory and gate calculation cost. About 4.0 TiB free was visible, without a private quota reservation.

## Reproduction

With the T67 hashed ZIP already extracted to a private publisher directory, use the wheel manifest with pip's require-hashes mode and the PyTorch cu128 extra index. Set PYTHONPATH to the isolated dependency target, CUDA_VISIBLE_DEVICES to the allocated device index, OMP_NUM_THREADS and MKL_NUM_THREADS to 4, OPENBLAS_NUM_THREADS to 1 and CUBLAS_WORKSPACE_CONFIG to :4096:8. Use verification.json to select the exact publisher pytest targets and generate publisher.xml. The engineering runs take the publisher path, an empty output directory and mode compare or native. Use a 900 s external wall timeout for the bounded native command. Enable nvidia-smi monitoring separately at 250 ms as reflected in the retained receipts. The verifier takes the T68 artifacts directory, T67 artifact directory and original ZIP. It performs only an eight-step replay of the same engineering checkpoint.

T67, T66, T65, T64, T50 and T47 dispositions were preserved. Frozen M05–M10 were unchanged. [Verification lock](verification.json) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
