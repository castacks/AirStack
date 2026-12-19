# T107 | Discrete route-stride active perception

**Disposition C.** The frozen utility selected stride 3 in every adaptive
arm and the forecast produced no change in acquisitions or estimates.

- [Frozen protocol](PROTOCOL.md)
- [Active perception and navigation formulation](ACTIVE_PERCEPTION_FORMULATION.md)
- [Route environment and clean admission](ROUTE_INDEXED_ENVIRONMENT.md)
- [Navigation policy evaluation](NAVIGATION_POLICY_EVALUATION.md)
- [Machine-readable results](results.json) · [Evidence archive manifest](evidence.json)

Reuse the [T105 evidence archive](../tide-t105/TRAJECTORY_MANIFEST.json),
[T106 estimator](../tide-t106/README.md), and Python 3.12 with the pinned
[T102 CPU environment](../tide-t102/README.md). From this directory:

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
python3 -B -m unittest -q test_study107
scratch="$(mktemp -d)"
timeout 900s python3 -B study107.py /root/ore-ms-artifacts/t105-isaac-20261219 "$scratch/replay"
```

The archived mission streams preserve route/time/acquisition joins, issue
packets, actions, factor outcomes and pose estimates. Wall times are
runtime observations and may vary on replay.
