# T106 | Forecast-conditioned temporal RGB-D estimation

**Disposition C.** The RGB-D graph passed and all eight histories returned
all poses. Forecast-conditioned scores changed, with identical resident
sets, realized factors and errors across all arms.

- [Frozen protocol](PROTOCOL.md)
- [Temporal estimator formulation](TEMPORAL_ESTIMATOR_FORMULATION.md)
- [Keyframe retention mechanism](KEYFRAME_RETENTION_MECHANISM.md)
- [Trajectory estimation evaluation](TRAJECTORY_ESTIMATION_EVALUATION.md)
- [Machine-readable comparison](results.json) · [Evidence manifest](evidence.json)
- [Trajectory error](trajectory-error.svg) · [Keyframe retention](keyframe-retention.svg)

This offline comparison reuses the [T105 trajectory](../tide-t105/README.md)
and the frozen T87/T100 transport and T101 nominal measurement-conditioned
M08 implementation. Use Python 3.12 and the pinned
[T102 dependencies](../tide-t102/README.md). On the research host, the
archive and its extracted trajectory share the input directory below.
From this directory:

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
python3 -B -m unittest -q test_study106
out="$(mktemp -d)"
timeout 900s python3 -B study106.py /root/ore-ms-artifacts/t105-isaac-20261219 "$out/replay"
python3 -B figures.py "$out/replay" "$out"
```

Per-step wall times are environment-dependent. Raw pose, issue and graph
streams and hashes are preserved outside Git. The dashboard retains
T105 observation availability, full M11 acceptance open, INT-17 on hold,
M12 HIL deferred, and M13 unauthorized.

The clean control ran once. The initial comparative pass stopped at
the terminal frame because the frozen positive-duration OU transition
rejects an elapsed time of zero. The permitted correction explicitly
carries the same issue marginal forward at that terminal boundary,
which has no future observation. The corrected comparison retains the
original clean receipt and all frozen scientific settings.
