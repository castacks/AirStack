# Measurement-conditioned predictive evaluation

**Disposition B.** Under a simulated T90 issue measurement, RGB
gradient-energy forecasts retained material improvement over both
controls at short and intermediate horizons in both encoding assumptions
and both noise arms. The predeclared long-horizon condition remained
unresolved. No tier crossed from a material pass to a demonstrated
failure of the materiality criterion under the other noise or RGB
encoding assumption.

All 12 fresh atmospheric histories passed the upper spectral guard.
Peak spectral optical depth was **0.27973**, within 0.30. Each history
contributed six RGB pairs per horizon and three, six and five LWIR
pairs at short, intermediate and long horizons. Maximum elapsed times
were 1.800 s RGB and 1.601 s LWIR. These are the frozen T100 pair
sets. The evaluation scored 1,200 paired rows across the two noise
arms. The pilot scene is reused, and intervals resample atmospheric
histories only.

## Posterior concentration and uncertainty

Each noise arm contains 192 unique issues and uses 2,048 particles
per issue. Values below are medians with ranges. The candidate and
issued posteriors coincide in this run.

| Quantity | Nominal T90 noise | Higher read and NETD noise |
| --- | ---: | ---: |
| Absolute ESS | 283.88 [42.38, 353.29] | 522.23 [55.72, 638.82] |
| Normalized ESS | 13.86% [2.07%, 17.25%] | 25.50% [2.72%, 31.19%] |
| Maximum normalized weight | .00502 [.00400, .03367] | .00265 [.00215, .03550] |
| Posterior issue-burden SD | .02614 [.02335, .02798] | .04989 [.03612, .05268] |
| Width of 90% posterior burden interval | .08636 [.07891, .09508] | .16371 [.11741, .17406] |
| Fallbacks / invalid or degenerate issues | 0 / 0 | 0 / 0 |

All normalized weight sums passed the 1e−12 check. ESS is
`1 / Σ wᵢ²` and measures weight concentration. Historical T90 ESS was
170.20/2048 (8.31%), under a different issue configuration. Higher
noise increased median ESS while widening the posterior and increasing
mean absolute issue-burden error from **.0211 to .0394**. No noise
parameter was adjusted to increase ESS or downstream skill.
[Issue receipts](posterior-issues.jsonl)

![Posterior concentration and atmospheric uncertainty](posterior-concentration.png)

## Gradient-energy CRPS by horizon

Relative difference **P2 minus comparator**, in percent. Brackets are
paired 95% intervals. Negative values favor P2. P0 is reactive, P1
is measurement-conditioned persistence, and P3 uses the supplied
latent state.

| Nominal arm | Horizon | P2 vs P0 | P2 vs P1 | P2 vs P3 |
| --- | --- | --- | --- | --- |
| RGB-E0 | Short | −13.00 [−15.65, −10.28] | −11.61 [−14.19, −8.97] | −1.35 [−2.31, −0.32] |
| RGB-E0 | Intermediate | −14.66 [−19.85, −9.02] | −11.57 [−16.60, −6.17] | −3.12 [−4.96, −1.11] |
| RGB-E0 | Long | −8.70 [−13.63, −3.86] | −5.53 [−10.18, −1.06] | −2.21 [−4.47, −0.06] |
| RGB-E1 | Short | −9.19 [−11.47, −6.97] | −8.12 [−10.32, −5.97] | −0.87 [−1.47, −0.20] |
| RGB-E1 | Intermediate | −13.15 [−16.99, −9.44] | −10.26 [−13.67, −6.95] | −2.44 [−3.82, −0.89] |
| RGB-E1 | Long | −9.51 [−15.09, −3.93] | −5.89 [−11.23, −0.58] | −2.49 [−5.07, −0.04] |
| LWIR-E0 | Short | −13.03 [−14.99, −11.28] | −11.48 [−13.24, −9.84] | −0.34 [−1.22, +0.56] |
| LWIR-E0 | Intermediate | −4.82 [−6.28, −3.12] | −3.86 [−5.29, −2.21] | −0.84 [−1.17, −0.41] |
| LWIR-E0 | Long | −3.01 [−4.45, −1.48] | −1.92 [−3.26, −0.51] | −0.91 [−1.41, −0.41] |

Under higher noise, the RGB P2–P1 short changes were −11.98%
(E0) and −8.39% (E1), intermediate −11.93% and −10.64%, and
long −5.55% and −5.85%. Both long intervals include reductions
smaller than 5%. LWIR again met the gradient-energy criterion only
at short horizon. Thermal response sensitivity outside the fixed
affine assumption remains untested. Absolute CRPS, every higher-noise
interval, and minimum structure-tensor results are in [the score
receipt](results.json).

![Persistence and oracle gradient-energy comparisons](measurement-oracle-comparison.png)

## Information transfer and scope

For nominal RGB, P2 reduced burden CRPS versus persistence by
7.2%, 11.1%, and 5.2% in horizon order. The intermediate and long
intervals include zero. Higher noise reduced those point gains to
0.6%, 5.8%, and 3.6%, all with intervals spanning zero. Effective
transmission shows the same pattern. For nominal LWIR, P2 burden
CRPS was higher than persistence at short and intermediate and
lower at long, with intervals spanning zero. Higher noise showed
a short-horizon LWIR burden penalty of +5.3% [1.5%, 11.1%].

P2's RGB burden CRPS was 21.1%, 8.5%, and 2.9% higher than P3
under nominal noise, and 55.0%, 20.5%, and 8.4% higher under
higher noise. The transmission penalty tracks those changes.
Nevertheless, the plug-in P2 crop gradient forecasts slightly
outscored P3 in several arms. P3 is an oracle for issue state.
The fixed 10 m ratio is only an approximation for crop
information, so an oracle state does not guarantee the lowest
image score under this mapping. The image result does not
establish that noisy measurements contain more atmospheric information.

The three jointly timestamp-admitted stems still withhold a paired
multispectral decision. There was no pose re-estimation, adaptive
fusion, trajectory evaluation or learned-stack validation. Simulated
photometry and the assumed T100 image-domain transfer provide
controlled sensitivity evidence. They establish no empirical
atmospheric skill or physical camera calibration. Physical
calibration remains deferred to M12 HIL under the
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**Next action for Director review.** Review a prospectively timed
physical measurement comparison at the M12 HIL bench to test whether
the short-horizon image-information gain survives independently
measured atmosphere and sensor response.
