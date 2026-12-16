# Issue-to-candidate receipt

The [machine receipt](receipt.json) embeds the exact T08 verdict and decision
context, hashes of issue and candidate products, and all B01/B02/B03 and
A01 outputs for the fixed record and stale control.

| Synthetic event | Time from reset | Bound evidence |
| --- | ---: | --- |
| Issue RGB/LWIR samples end | 0.995 s | Common target center, 10 m path, same reset and camera frame. Issue integer codes 532, 496, 350, 2401. |
| Issue samples available | 0.998 s | Adapted scalar bytes and path association. |
| Forecast cutoff | 1.000 s | Only the strict issue CSV reaches M09/M08. Frozen M08 produces an out-of-domain abstention, with no samples, publication or arrival. |
| Candidate samples end | 3.000 s | The same 10 m first-hit support under the authored clock. RGB integration uses the assumed 4 ms. The LWIR event is a point timestamp since integration is unavailable. |
| Candidate samples available | 3.003 s | Modalities co-indexed; projection and validity mask pinned. |
| Decision | 3.005 s | Current PF1 data are 5 ms old. Both B01 and B02 reported `no_component`. A01 returned `no_candidate` with blank confidence. |

The software generated the candidate only after the issue output was read.
Monotonic software timestamps are retained separately from the synthetic
clock. Opportunity ID 0 identifies the decision slot. Since no candidate
issued, the T08 request leaves candidate association, decision path and
arrival empty. Frozen T08 returns **UNAVAILABLE / missing_candidate_path**.
It cannot admit the M08 abstention. Disabled and missing-context T54 runs
preserve the primary A01 row byte for byte.

The pre-existing matched M08 control reproduces the frozen +2 s row exactly.
The pre-existing T54 positive receipt admits on its own realization and
exercises withholding. In the isolated spatial negative, a 4 m foreground
path digest replaces the 10 m forecast path digest and the altered payload
bytes are resealed under the control arrival. T08 rejects it as
`forecast_path`, and T54 preserves the control baseline. Neither control
provides a forecast for T88. [T08](../predictive-interface/README.md) ·
[T54](../../m10/forecast-consumer/README.md)

At the authored burden 0.5 and 10 m center path, the T87 scenario gives
550 nm and 11 µm direct fractions **0.88692 and 0.94950**. The same numeric
input in the frozen M08 optical map yields **0.49411 and 0.86936**. T87 uses
its explicit 0.024 m⁻¹ per unit burden scale at 550 nm and the Mie extinction
ratio at 11 µm. These are distinct optical mappings. The 10 m M08 support
does not represent the 4 m first hit. [T81 forecast semantics](../tide-t81/FORECAST_SEMANTICS.md)
