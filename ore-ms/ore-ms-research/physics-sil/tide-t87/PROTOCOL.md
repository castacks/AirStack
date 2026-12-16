# T87 protocol

**Question.** Can a first-hit RGB–LWIR operator recover analytical radiance
limits, resolve a bounded fog perturbation and preserve the frozen inference
contracts? The stop point is four regimes, one interface roster and numerical
sensitivity to the declared droplet radius and burden scale.

| Input | Fixed design |
| --- | --- |
| Geometry | M04 stationary pinhole and opaque rectangles, 33 × 25 co-indexed pixel-center rays. T58 qualifies native first-hit scene annotations separately. |
| Ground truth | Target covers columns 12–20 and rows 9–15 inclusive on a zero-indexed grid. Foreground covers columns 12–16 and rows 8–16. Known target center (16, 12). Planes at 10 m target, 4 m foreground, 12 m background. Labels stay scorer-side. |
| Four conditions | Clear, nominal homogeneous fog, partial solid obstruction, and nominal fog with the same obstruction. Camera, illumination and material stay fixed. |
| Section 10 gates | Analytical radiometry error below 1e−10 W m⁻² sr⁻¹, slant error below 1e−12 m, independent Mie test below 1e−7 absolute, sampled variance within 2%, spectral/radius refinement below 3e−4 for relative total radiance and absolute mean transmission. Require zero geometry disagreements, exact rail responses and seed reproducibility. |
| Interface controls | Exercise actual M09 CLI, M10 contrast frontend and isolated A01, plus T54. Reuse the clear exposure as a 21 ms stale decision control. Retain a frozen M09 positive control. Exclude quality/accuracy benchmarking. |

Reuse [M01–M04](../../01_SCIENTIFIC_REFERENCE_CATALOG.md), [M08](../../m08/SCIENTIFIC_MODEL.md),
[T54](../../m10/forecast-consumer/README.md), [T57](../fusion-propagation/t57-design/README.md),
[T58](../target-scene-validation/README.md), [T84](../tide-t84/README.md) and the
[T85](../tide-t85/README.md) and [T86](../tide-t86/README.md) evidence. The fixture
does not require an Isaac launch.

## Reproduction

From this directory, using Python 3.12 on Linux with the pinned CPU dependencies
in [requirements.txt](requirements.txt). A01 uses the frozen Linux Landlock
entry point (ABI 4 or higher). Output goes to new temporary directories.

```sh
export OPENBLAS_NUM_THREADS=1 MPLBACKEND=Agg
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B verify.py "$out/numeric"
PYTHONHASHSEED=1 python3 -B smoke.py "$out/interface"
cmp evidence.json "$out/numeric/evidence.json"
cmp smoke.json "$out/interface/smoke.json"
```

The code hashes cover the four seeded noisy code rasters. The interface evidence
also hashes its input rasters and scorer geometry. The [results](FOUR_REGIME_VERIFICATION.md)
specify the scope of the numerical tolerances.
