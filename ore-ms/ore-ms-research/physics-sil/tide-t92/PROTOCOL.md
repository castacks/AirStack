# T92 protocol

Baseline `5f39801f0219a6c7f06e014177d29533d7ecac28`. Qualify a separate
opt-in A01 correctness map, with the frozen proposal model, ten score bins
and 0.4 issuance cutoff. A correct proposal requires a present and visible
target and localization within 1 PF1 pixel of the independently declared
center. A proposal on an absent or fully hidden target is false. Record
every opportunity, including misses and abstentions.

Use T91's unchanged present and absent fixtures, with 10 m target range
and nominal fog burden 0.5. Add a fully hidden negative solely for the
frozen negative safety check. Place the existing opaque foreground material
on a centered 4 m plane with half extents 0.30 × 0.24 m. Its projection
covers the full T89 target outline and all nine discrete target rays.
Use independent masks for target identity and visibility. Keep the
calibration and holdout scene templates fixed and claim conditional
replication over electronic noise only. Treat RGB and LWIR as one paired
opportunity per independent sampled noise seed. The fixed atmosphere and
scene templates provide no independent environmental or geometric sampling.

Use 96 unique seeds per scene in each split, 576 total raster opportunities
plus the single primary replay if qualified. Calibration seed blocks
920000–920095, 921000–921095, 922000–922095; holdout 930000–930095,
931000–931095, 932000–932095 in present/absent/hidden order. Keep T91 seed
9101 and all evaluation records out of calibration. No post-result sampling.
Generate current inputs once per replay. Evaluate truth outside the frozen
isolated inference process.

Use the frozen bin convention and Laplace map (correct+1)/(proposals+2).
Qualify a bin only with at least 73 independent proposals and two-sided
95% Wilson lower correctness bound ≥0.95 on calibration. Use the frozen
Wilson z=1.96. Freeze its probability before holdout. Require the same
support and correctness bound on holdout for every bin mapped at or above
the frozen cutoff. In each split require a nonzero number of correct
issuances and Wilson upper false-issuance bound ≤0.05 separately for
absent and hidden. Require holdout ECE ≤0.05 on mapped proposals.
Report undefined rates as null. Preserve no-proposal cases in the task
denominators. Report RGB and LWIR proposal metrics without applying the
A01 correctness map. Risk–coverage points use observed decision policies
with no threshold sweep. Location and detection claims stay scoped to
these scene templates.

After qualification, replay the exact T91 primary issue and exposure in
order, using the explicit calibration. Attempt actual T08 under the
existing nominal producer contract, with trusted path and observation
bindings only where supported. Do not authorize a new trusted producer
or relabel the T90 scenario forecast as nominal M08. Record actual
publication or refusal and actual T54 behavior. A candidate can qualify
without an eligible forecast. No four-regime simulation or policy comparison
may run before actual admission. If admitted, seal a separate bounded,
disjoint evaluation protocol before generating any evaluation outcomes.
Require byte-identical replay except monotonic execution timestamps.
