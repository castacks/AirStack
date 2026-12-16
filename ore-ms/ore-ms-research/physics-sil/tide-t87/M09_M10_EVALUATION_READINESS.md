# M09–M10 interface readiness

| Entry point | T87 result and admissibility |
| --- | --- |
| Frozen M09 `infer.py` | Four T87 `domain_unknown` inputs abstain with their code fields blank. A frozen matched M08 issue row, used with the CLI's holdout join flag, issues in RGB, LWIR and joint modes through checkpoint `physics-768-901`. |
| Frozen M10 B01/B02 → A01 | B01 and B02 found a component in all four nominal exposures. Isolated A01 issued four decisions, and abstained on the reused clear pair at 21 ms age. The scorer geometry was inaccessible to the isolated process. |
| Frozen T54 | For each T87 decision, enabling the gate with missing admitted forecast bytes produces byte-identical fallback. Frozen T54 fixtures independently cover the admitted withholding branch. |

The M10 adapter scales only the simulated 14-bit radiance range onto a 12-bit
test range. Registered, co-indexed samples and rail masks satisfy the array
and timing schema. PF1's original focal length (20 px) and detector signal
transfer differ from T87. Frozen A01 qualification bins therefore supply
software outputs only. M09's M07 likelihood is narrower still and requires
the original issue-time nuisance constraints and detector transfer. Assigning
M09 `matched` or injecting T87 truth or post-issue pixels would bypass that
contract.

The [smoke register](smoke.json) retains authored cutoff, sample,
availability and decision times, case/reset IDs, expected support, configuration
and array hashes, modality order and fallback audit. Absolute ns times are
synthetic timestamps. The sample age maps locally to M10's 2,000 ms decision
axis. There is no T08 receipt for T87. The separately replayed M08 marginal
remains on its own 10 m spatial support and issue context.

| Subsequent comparison | Entry requirement |
| --- | --- |
| Instantaneous only | Qualify the projection/code conversion and hold out independently specified target, absence and geometry support. Lock a development-qualified policy. |
| Existing forecast veto | Use the same decisions and qualify pre-issue sensor code provenance, path association, timing and T08 receipt. Test the frozen veto with fallback and common denominators. |
| Forecast-conditioned reliability | Needs a separately accepted mapping from allowed forecasts to task outcomes, including paired-error dependence and independent calibration. No mapping or new weights are estimated here. |

A01 center, candidate support, modality availability and abstention are
potential perception signals for VO. VO separately needs a time-aligned
feature-track or match interface with geometric inliers, track continuity and
independent pose reference. Center detection does not measure those quantities.
