# T76 | Execution outcome

**T76 stopped at a locked execution gate**

Guarded attempt stopped. spin-up stationarity.

- Guarded process exit status 2.
- Last recorded native step 28069, solver time 60.00110294688065.
- Workflow airstack-dev-372 and device GPU-17194e29-090d-757c-9af0-2b3687c5fee8.
- Box manifest entries verified against local outputs 7.
- [Execution and archive receipt](outcome.json) · [Guarded process log](execution.log) · [Box archive](https://app.box.com/folder/447259962822)

## Spin-up screen

The guarded solver reached the first native crossing of t=60 at step 28,069 and stopped on the locked stationarity rule. The terminal crossing diagnostic is preserved separately from the 28,068 committed native steps. An independent reaggregation of those rows and the crossing diagnostic reproduced the four duration-weighted block means.

| Fixed interval | K | K deviation | Scalar half-variance | Half-variance deviation |
|---|---:|---:|---:|---:|
| [40,45) | 0.521574 | -9.77% | 1.505989 | +1.66% |
| [45,50) | 0.727775 | +25.90% | 1.444158 | -2.51% |
| [50,55) | 0.602525 | +4.23% | 1.268407 | -14.38% |
| [55,60) | 0.460357 | -20.36% | 1.707029 | +15.23% |

Window means were 0.578058 for K and 1.481396 for scalar half-variance. Both metrics missed the 10% limit. Maximum relative spectral divergence over the observed spin-up was 1.198e-14, below 1e-12. The published CUDA weighted bincount emitted the known deterministic warn-only message.

The history stopped before the first sampling opportunity. The archive contains zero scalar frames and zero full-state checkpoints. A fresh streamed Box read matched the native-journal tarball SHA-256, and each of its 28,068 entries matched the corresponding local receipt byte-for-byte.

[Independent spin-up reaggregation](independent-spinup.json) · [Monitoring summary](monitor-summary.json) · [Sealed verification artifacts](verification-archive.json)

Both scoring tiers remain ineligible or unevaluated. The attempt carries no independent replication conclusion.

## Next scientific milestone

Compare the preserved kinetic-energy and scalar source/sink balances across the fixed T76 blocks with the archived T71 spin-up. Use that audit to decide whether a separately authorized replication design is warranted.
