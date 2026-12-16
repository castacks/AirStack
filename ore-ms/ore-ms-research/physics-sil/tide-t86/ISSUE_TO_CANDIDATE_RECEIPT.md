# Physical issue-to-candidate receipt

There is no recorded physical forecast issue or candidate for the
selected pair. **The first refusal** is at observation admission.
The native image identities and nominal timestamps are pinned, but
the candidate optical path and exposure/radiometry cannot be bound.
There is no observed decision time, and the 245.0 s archive anchor is
only a sampling key. Neither it nor the adjacent retained frame defines
an issue or a forecast target.

| Boundary | Required independent/custody evidence | Existing status |
| --- | --- | --- |
| Path identity | Per-band surveyed endpoints and transform, registered target/foreground support, slant length and uncertainty, opaque episode/reset and path identity | Missing physical path and label. Published RC7 intrinsics/extrinsics are partial orientation evidence. |
| Issue exposure and information | Native exposure start/end, readout and independently observed receipt, mapped clock/epoch and uncertainty, exact code/mask and transform hashes, admissible nuisance settings and issuance cutoff | Nominal timestamps and payload digests only. Actual information available by a cutoff cannot be reconstructed. |
| Forecast issue and target | Witnessed issue, immutable model/configuration, issue input and output hashes, actual admitted channels/status/flags/ESS, claimed quantity/units and supported path, target time and horizon | None on this physical record. The frozen synthetic default is +2 s, 10 m, conditional burden/direct transmission. |
| Receipt | Independent receiver time and exact per-band byte digest witnessed before target exposure begins, with measured clock mapping and separate uncertainty | Missing. T54 authored receipt and pinned frozen issue replay exercise software only. |
| Candidate exposure and decision | Actual RGB/LWIR target windows and availability, synchronized registration/rail masks, B01/B02 proposal geometry and matching path, A01 row with actual decision time/status/reason, and any T54 outcome | None. No M09 inference, M10 decision or T54 consumption is evidenced for this pair. |
| Independent scoring | Target presence, visible support/feasibility, surveyed registered reference center and uncertainty held by scorer, joined after issue and policy output seals | None. Detector confidence cannot supply a label. |

For a future T08 v1 claim the mapped target exposure end must equal the
observed issue time + 2,000,000,000 ns on the witnessed integer counter.
The latest plausible full-byte receipt must precede the earliest plausible
target exposure start, with the same conservative order check on issue
input delivery versus issue cutoff. Preserve original counters, mapped
times, uncertainty, any dropped frame, and separate reset identity.
Association must establish the forecast's exact declared model ray and
its physical uncertainty tube before use. A clock fit to the target
images, pasting nominal header offset into an exposure or arrival field,
substituting a different slant path, or using future reference labels
would invalidate this chain. The partial record supports neither a
prospective-evidence nor a leakage-free physical replay claim.
[T08 admission](../predictive-interface/README.md) · [T57 timing design](../fusion-propagation/t57-design/README.md#timing-and-record-join)

The frozen M08 row is an issue-relative marginal, with 128 burden draws,
flags and ESS. Its transmission map is model-specific. M09 consumes
admitted issue codes for an environmental forecast surrogate and
novelty score. The actual task detector inputs belong to M10's B01/B02
frontends and their calibrated PF1 code/mask interface. A01 reports an
issue with center/probability/reason or an abstention. T54's optional
test veto can only withhold an already-issued decision. All of these
physical-row outputs remain absent from the chosen record.
[M08 contract](../../m08/contract.py) · [M09 inference](../../m09/infer.py) · [M10 policy](../../m10/experiment/model.py) · [T54 interface](../../m10/forecast-consumer/README.md)
