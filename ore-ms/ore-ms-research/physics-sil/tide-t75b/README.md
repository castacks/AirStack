# T75B CUDA exporter qualification

**BLOCKED** for T76 on 14 December 2026. The bounded exporter and restart tests passed. Isaac Kit shared the GPU. The [readiness matrix](T76.md) separates allocation, engineering and scientific evidence.

## Allocation and provenance

The OSMO JSON query for [airstack-dev-372](https://airlab-share-01.andrew.cmu.edu/workflows/airstack-dev-372) matched local hostname `cceca84f4f1b4946-dc656845ea444c60` to UUID `cceca84f4f1b49468db9916bef230210`, pool airstack, workspace task. RUNNING at 18:35:58 UTC with 21 h 54 min 43 s remaining. Start 14 December 16:30:42.422116 UTC plus 86,400 s gives 15 December 16:30:42.422116 UTC. The live spec enables AUTOLAUNCH and ISAAC_SIM_LIVESTREAM. The [W0 proposal](../tide-t76-w0/README.md) did not establish isolation on this pod.

- RTX PRO 5000 Blackwell `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`, 45,739 of 48,935 MiB free at preflight. NVIDIA reported Kit PID 4145 using 2,628 MiB before and after. Scheduler isolation and physical UUID binding remain unverified.
- 10 CPUs, 48 GiB cgroup RAM with 35,564,113,920 bytes charged at preflight including cache, leaving 15,975,493,632 bytes below the limit. Host MemAvailable was 202,749,579,264 bytes. Zero cgroup OOM events. Storage request 500 GiB, overlay free 4,320,745,017,344 bytes. A private temporary file in /tmp/t75b physically allocated 110,000,017,408 bytes and was released.
- Driver 580.126.20 supports CUDA 13.0. The isolated [hash-locked environment](../tide-gpu-qualification/requirements-cuda.txt) used Python 3.12.3, PyTorch 2.7.1+cu128, CUDA runtime 12.8.57 and cuFFT 11.3.3.41. The host initially lacked Torch. Isaac's bundled Torch stayed separate.
- Branch ore-ms-orb-development, local HEAD `17234a7715730347c01303316753ed5bea819816` includes W0. All [ten baseline files](baseline.sha256) matched Git e4d8832f2 and the [Box CPU evidence](https://app.box.com/folder/447210052722) tarball SHA-256 `bdfb766004f1adcf798e149418b318cff6bc6ee31dbffc02ac05d5d0107b1caf`. All 569 extracted members matched [T71 provenance](https://app.box.com/folder/446736911841) TIDE-code-v1.0.zip SHA-256 `68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80`.
- Solver SHA-256 `f68f02baf0b8a22186ac06686db873f74f612214169c8c221ddf297ab4256f1f`, scalar integrator `fe5e8504e3c1fa33a637e45a8409fa352f53faeb08a1f83dbc65d23f5fb55b7c`. Only the engineering harness received a [CUDA patch](cuda.patch). The frozen exporter and integrators were unchanged.

## Bounded measurements

The [fixture receipt](fixture.json) covers five native steps at 256³ FP64 with ν = κ = 0.0024, engineering seeds 919004–919006, a fault worker repeating step 3 and a restart repeating steps 3–5. The 55% allocator cap and 900 s timeout applied. All 23 selected [publisher regressions](../tide-gpu-qualification/verification.json) passed in 3.11 s. CUDA warned that weighted bincount during publisher initialization can vary. The journal uses CPU shell reductions on full fields to avoid unordered GPU bin sums. Exact restart is a same-checkpoint result. Independent initialization can differ.

- All 50,331,648 FP32 scalar cells matched bitwise across three serialized full and reduced frames. The full path evaluated the publisher run_scalar_hit.py frame expressions on the same states. Native times 0.0019833890321101257, 0.005950167096330377 and 0.009916945160550628 were the first crossings at steps 1, 3 and 5. The engineering schedule exercises output logic independently of production turnover selection.
- Step 2 sealed the complex velocity, scalar, OU state, OU generator, Python, NumPy, Torch CPU and CUDA RNGs, controller, counters and journal digest. CUDA RNG was deliberately perturbed before restoration. Exit 86 after frame 1 publication left one orphan and three partial files. Replay reconciled the orphan and reproduced all 12 committed files including the final checkpoint byte for byte. A conflicting replay was rejected. Uncommitted partial files were ignored. No missing or duplicate frames occurred.
- The [independent audit](audit.py) checked all five journals and reconstructed Parseval sums, spectra and divergence at steps 2 and 5. It compared injection to the saved solver field. [Results](audit.json) include the signed trapezoidal balances over steps 1–5, normalized by absolute integrated source plus sink. K error was 0.6370%, scalar half-variance error 0.0555%. Maximum relative divergence was 4.208e-16. Both resolution minima were 2.0286. All checked states were finite. The five-step mean yielded A2 100% and **A4 17 upticks**. This startup sample misses the zero-uptick criterion. No production window, equilibrium or stationarity claim follows.
- Parent Torch peaks were 8,212,131,328 bytes allocated and 8,495,562,752 reserved. Parent and fault-worker peak RSS were 3,813,152 and 3,321,464 KiB respectively. Peak observed fixture disk allocation at publication was 5,196,976,128 bytes. Three 67,110,505-byte scalar files averaged 380.9 MB/s including transform, CPU transfer and durable frame/journal commit, excluding stepping, diagnostics and legacy comparison. Checkpoint publication took 2.502, 2.377 and 2.415 s including hash and seal, excluding state assembly. Each checkpoint was 946,880,661 bytes.
- [Box archive](https://app.box.com/folder/447238136979) at `ore_ms:ore-ms/T75B-372-20261214` retained [12 objects](box.sha256), 2,095,130,186 bytes. Upload took 43.287 s, fresh download 12.026 s and independent sha256sum 1.720 s. All matched. The [three full frames](legacy.sha256) in legacy/ also matched after separate read-back. Box reported 674,734,526,903 bytes free at preflight. Capacity remains unreserved.

## Reproduction

From physics-sil use an empty private WORK directory with the verified publisher ZIP at WORK/src/source.zip and its members extracted alongside. Use the hash-locked dependencies above in WORK/lib. Check the assigned GPU and free memory first. The local fixture output was /tmp/t75b/run. The patch applies only to a temporary copy of the hash-checked CPU fixture.

```bash
set -eu
sha256sum -c tide-t75b/baseline.sha256
mkdir "$WORK/harness"
ln -s "$PWD/tide-t75" "$WORK/tide-t75"
cp tide-t75a/fixture.py "$WORK/harness/"
patchfile="$PWD/tide-t75b/cuda.patch"
(cd "$WORK/harness" && git apply --unidiff-zero "$patchfile")
export PYTHONPATH="$WORK/lib:$PWD/tide-t75a" PYTHONDONTWRITEBYTECODE=1
export CUDA_VISIBLE_DEVICES=0 OMP_NUM_THREADS=4 MKL_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 CUBLAS_WORKSPACE_CONFIG=:4096:8
timeout 900 python3 "$WORK/harness/fixture.py" "$WORK/src" "$WORK/run" "$WORK/fixture.json" --size 256
python3 tide-t75b/audit.py "$WORK/run"
```

The patched fixture SHA-256 is `448e35cc2d919ec6561abe48c5de156dfeb668ebb3f3e7ebe660978740885467`. No workflow controls, simulator changes or scientific history were executed.
