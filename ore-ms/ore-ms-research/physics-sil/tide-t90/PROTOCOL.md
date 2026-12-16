# T90 protocol

Baseline `2076bcb6a5373899179ba942dd0030ac92c9b000`. Use the existing T89
1.2 m square target and 10 m center ray. The primary issue is the exact
fixed-seed T89 simulated observation, with R/G/B/LWIR adapted codes
547/505/353/2400 in the T87 code domain. The scorer-only authored burden is
0.5. The provider sees current codes, modality and geometry identity and
the fixed sensor/model configuration. Keep future observations absent.

Use a normalized code-bin law. RGB is a Poisson electron count convolved
with Gaussian read noise. LWIR is local NETD-derived Gaussian radiance
noise with exact adapted bin edges. Include rails in numerical probability
checks and preserve the frozen policy of excluding rails from conditioning.
For the Poisson sum, truncate above the larger of the mean and finite
upper bin edge by at least 16 square roots of that value plus 64 electrons.
Verify numerical tails in probability or log space as appropriate.

Compare the candidate's signal and noise scales against T89's independent
scalar reference with relative tolerances 1e−9 and 1e−7. Require full-bin
mass and Gaussian limiting cases within 1e−12, central log probability
agreement within 1e−9, and a fixed-seed noise sample (100,000 paired draws)
with variance and cross-channel covariance errors within 2% of the
respective conditional variance and product of standard deviations.
Check the zero-shot limit, rail tails and finite remote log probabilities.

Use frozen M08 bank, grid interpolation, log weighting, ESS floor (24) and
128-quantile marginal compression. Compare to independent log-sum-exp
normalization at the same grid-interpolated values (1e−12 maximum weight
difference), and check direct code likelihood on the original bank support
with total variation ≤ 0.001. Record prior and posterior summaries at the
existing horizons. No new dynamics or training. Use tagged prior fallback
for missing/rail-only input or noninformative or sub-ESS weights, and
abstain for unsupported path/domain or future inputs.

Use the T88 synthetic issue timing convention, with samples available by
0.998 s and cutoff at 1.000 s. Keep the native forecast product on the
declared 10 m support. M09's guarded invocation may verify abstention. Stop
before T08/M10/T54 if M09 has no compatible observation interface. Do not
manufacture an arrival or candidate receipt. Require byte-identical primary
and posterior receipts under distinct Python hash seeds.
