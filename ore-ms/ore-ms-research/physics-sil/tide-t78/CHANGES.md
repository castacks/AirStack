# T78 v1 | Requirement comparison against T75

| Requirement | T75 | T78 v1 |
|---|---|---|
| Solver and scientific candidates | Publisher 256³ FP64, same forcing and transport. Frozen S and ST | Retained. Fresh independently derived seed triplet |
| Spin-up age | First native crossing of t=60 | Retained. Report common and realized turnover-normalized age |
| Four five-unit blocks | Near-constant K and half-variance required before collection | Retained as fixed diagnostics. Signed budgets and turnover context go to Layer B |
| Hard stops | Numerical, resource and statistical admission | Layer A retains numerical, integrity, pressure, resource and finite-time safety limits. Four-block amplitude statistic moves out of hard stopping |
| Terminal checkpoint | First sampling checkpoint could be lost on failed statistics | Seal and verify the valid crossing state before statistical assessment. Reuse j=0 checkpoint on admission |
| Sampling and cadence | 60 turnovers, 1,201 first crossings and seven checkpoints | Retained, including archived rejection and restart evidence |
| Numerical acceptance | D1–D4, closure, divergence, resolution, A2/A4 and hashes | Retained. Technical failure withholds scoring |
| Equilibrium and inference | Short spin-up test and sampling block point deviations | Layer B interpretation plus Layer C joint equivalence of matched half-window means under dependence, ESS and block-width sensitivity |
| Interpretation of statistical failure | Spin-up failure prevents all sampling. Scorer refuses stationarity failure | Complete numerically valid histories can be scored descriptively. Inference remains ineligible with failed or uncertain stationarity |
| Scoring implementation | Frozen T76 release implementation of T75 | Algorithms, holds, geometry, thresholds and uncertainty unchanged. Proposed separate eligibility adapter |
| Compute and archive | 4 h/30k spin-up, 12 h/120k, 2 h verified read-back, 1 h margin, one attempt | Retained. Predeclared t₀ durable save may add in-run preservation time |
| Scientific disposition | Independent transfer and structural thresholds | Retained. Explicit supported, not supported and inconclusive exits without automatic repetition |

[T75 protocol](../tide-t75/PROTOCOL.md) · [T78 v1](PROTOCOL.md)
