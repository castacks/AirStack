# Reliability model

The task event is a PF1 proposal within 1 px of the independent visible
target center. No proposal or off-center proposal is a miss on a visible
target. A proposal on a hidden or absent target is false. Both outcomes
are tracked on a common history. A physically invisible target has zero
probability of a correct localization under this task definition.

| Quantity | Construction |
| --- | --- |
| Intrinsic contrast | Clear-path normalized signal difference from the same target and background materials. Independent RGB reflectance and LWIR ΔT ranges are frozen in the [protocol](PROTOCOL.md). |
| Observed contrast and CNR | Difference of mean rendered codes on independently specified target and background patches. CNR is a separate physical proxy using the center target and nominal background path means divided by combined single-pixel temporal standard deviation. RGB includes shot/read variance. LWIR includes emissive and reflected Planck terms and NETD-derived variance. |
| Conditional probability | Separate ridge logistic models per modality on visible development histories. Features are the predicted center/background contrast margin, current ROI contrast, partial visibility, and one interaction. Conditional probabilities are fitted to actual PF1 outcomes. |
| Predictive probability | Average conditional correctness over 128 equal-weight burdens. R0 uses the prior +2 s marginal with current observation evidence. R1 uses the conditioned issue marginal as persistence. R2 uses the conditioned +2 s marginal. |
| Mapping uncertainty | Refit on bootstrapped development histories and hold prediction inputs and forecast distributions fixed. Report separately from the atmospheric marginal spread and from paired holdout score uncertainty. |

The numerical target/background margin is a reduced feature for prediction.
Rendering independently computes full spectral direct and path radiance
at each first hit, then noise and quantization. The forward feature,
observed radiance/code contrast, atmospheric transmission and PF1
component score have distinct meanings. The T90 issue target material
and 10 m ray stay fixed. Varying the background does not alter the
fixed thermal ambient term in the prescribed T87 closure. The scene
settings and scheduled geometric visibility are available at issue.
The simulated future exposure and OU innovation remain scorer-side.

Joint outcomes are counted on paired histories, including a separate
contingency by visibility. No product of marginal correctness
probabilities is used. Candidate probabilities apply to the declared
synthetic contrast ranges and supported geometry and optical conditions.
T92's A01 calibration and frozen T54 remain unchanged.
