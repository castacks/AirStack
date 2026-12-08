# T50 locked CPU execution

The governing [T49 protocol](../public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md)
and [manifest](../public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json)
have SHA-256 digests
`76683604e9c7490bb603284b700e9e4016efe341dfcec8830d67e99e71f09584`
and `d398fbe38931cea6d495cbe9af2afb61af905849836d888fcde6d0da82c003fa`.
T50 records both digests, the execution source digests, and dependency
versions before reading the scientific endpoint.

Use the frozen interpretation below. Index arrays in C-order (x, y, z),
with the z gradient in the author configuration. Wrap the +16 native cell
partner along x. Blocks attach to anchors and carry their partners even
across the periodic seam. Obtain one block draw by sampling the number of
blocks at that scale uniformly with replacement via NumPy PCG64
`integers`, with ascending C-order block IDs and the T49 seeds. Recompute
both margins for each draw. Ties are given midranks and Kendall tau-b
tie corrections. The empirical cutoff-tie gate concerns each full cube.
Repeated pairs are intrinsic to the block bootstrap and keep their
multiplicity through those corrections. Any undefined draw fails its gate.

For the dependence diagnostic, write `G` for the Gaussian same-tail
retention reference, `A_L` and `A_H` for the two issue tail indicators
and `B_L,B_H` for the matching partner indicators. The pair residual is

```text
0.5 * [A_L (B_L - G) / mean(A_L) + A_H (B_H - G) / mean(A_H)]
```

where the denominators and ranks come from the complete cube. Its grand
mean is discrepancy divided by 100. Average by 64³-cell anchor block and
center by the grand block mean. Calculate three lag-one correlations using
the next periodic block in each direction. A constant residual grid leaves
dependence unresolved. This implements the centered block tail-residual
diagnostic, with all other numerical gates and margins taken from T49.

## Commands

Use CPython 3.12 with an isolated package target or virtual environment.
Dependencies are NumPy 2.3.5, SciPy 1.17.1, Numba 0.64.0, llvmlite 0.46.0
and numcodecs 0.17.1. No solver or device initialization is used. Retained
evidence includes the exact versions and original object hashes.

```sh
# Run from this directory. Use a fresh evidence directory.
out=/root/ore-ms-artifacts/t50
export PYTHONPATH=/tmp/ore-ms-t50-deps
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B score.py controls "$out"
python3 -B audit.py controls "$out"
python3 -B score.py score "$out" --data /root/ore-ms-artifacts/t49 --workers 4
python3 -B audit.py audit "$out" --data /root/ore-ms-artifacts/t49
```

The scorer writes an exclusive attempt marker before qualification and
endpoint access. The auditor reconstructs the native pairs from linear
indices, uses SciPy's expanded-pair Kendall tau-b and rankdata for original
cubes and five fixed draws per seed and scale, and checks all retained
draws' arithmetic and percentiles with an Owen's T reference. It also
reconstructs PCG64 draw rosters, the dependence diagnostic and the final
decision. The independent CDF controls include direct conditional
Gaussian integration. The audit does not import the scoring module.

[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
