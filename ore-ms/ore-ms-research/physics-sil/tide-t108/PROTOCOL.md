# T108 diagnosis and admission protocol

Baseline `235ae523e503dd364381c285ca799d6e8640e96e`. Accept T107 C
and retain its protocol and outcomes. Review only the pinned T105 route,
T106 estimator and T107 evidence. Full M11 acceptance remains open,
INT-17 held, M12 HIL deferred and M13 unauthorized.

1. Derive every pairwise action margin of the frozen T107 rule. Bound
   each margin over independent quality coordinates in [0,1], a
   superset of all supported tuples. Evaluate terminal caps separately
   from action labels. Check the algebra against the actual T107
   implementation at all corners, route indices, prior actions,
   localization flags and conditional hold availability. No weight sweep.
2. Verify archive and member digests. Audit the T107 clean admission
   summaries and degraded observed correspondences, PnP attempts,
   active factors and pose outcomes. Retain all rows. Measure score
   perturbations and feasibility headroom, not prospective policy gains.
3. Admit one alternative only if a pre-existing estimator requirement
   both distinguishes feasible actions in the supported evidence and
   can be mapped causally to an issue-time forecast with defensible
   support or risk bounds. The existing 12-inlier and centered-3D-rank
   PnP rules are the first candidate. An observed inlier count is
   eligible only after the arrival. Do not use arbitrary photometric
   or safety cutoffs, or estimate risk from unobserved counterfactuals.
4. If this evidence gate fails, close the supported domain with C and
   retain the difference between absence of a defensible trade-off
   and unavailable observations at other route/time combinations.
   Execute no alternative policy or fresh comparative histories.

Only if admitted, reuse the full T107 mission score with the existing
two-point lower paired interval gate over N2 and N1, common mission
constraints and one new fixed roster of seeds 108100–108107. The
precision and matched-coverage definitions remain those of T107.
This conditional clause authorizes no execution after a failed gate.
