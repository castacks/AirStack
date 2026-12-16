# Frozen-fixture forecast comparison

| Configuration | Burden mean 2 s | Burden variance 2 s | Burden mean 6 s | Burden variance 6 s | 6 s quantiles (2.5%, 50%, 97.5%) |
| --- | ---: | ---: | ---: | ---: | --- |
| Frozen C00 | .46812 | .021168 | .49200 | .034352 | .12742, .50092, .84247 |
| Paired C00 | .46884 | .021979 | .48373 | .035353 | .14396, .47818, .83451 |
| Fixed R1 | .47201 | .024673 | .49121 | .033506 | .15389, .49036, .83498 |
| Parameter-aware, rate only | .47196 | .024637 | .49111 | .033491 | .15261, .49016, .83465 |
| Parameter-aware, linked spectrum | .47280 | .024493 | .49103 | .033234 | .15595, .48953, .83129 |

Means and quantiles use the weighted support before 128-sample
serialization. Paired C00 uses the same coherent antithetic draw
coordinates as the candidate banks. The exact frozen C00 bank is
a separate comparison. Its differences from the paired C00 reflect
different integration support. A point mass on the original frozen
bank recovers serialized forecast samples, statuses and flags.

The largest mixture-vs-fixed mean change was .00079. The largest
variance difference was .000272, with negative sign. The largest
quantile change was about .0048. Every difference falls below the
preregistered materiality rule after accounting for integration
discrepancies. The largest mean difference between the two 8,192-draw
streams was .00187 for the rate mixture and .00260 for the linked
mixture. The linked mixture's largest mean difference between
order-five and order-nine parameter quadrature was .000025, versus
.000090 for order three to nine. Draw integration dominates parameter
quadrature error on these tested curves.

Frozen M08 policy outputs are conditioned on the matched issue,
prior fallback with missing codes, and abstention for unknown range
throughout all arms. The linked mixture changes two serialized RGB
event probabilities by one sample out of 128, or .0078125. The rate
mixture leaves all listed event probabilities unchanged. M08
provides attenuation event probabilities and issue guards, and does
not define an action threshold on those probabilities. Numerical ESS
depends on draw count and duplication across nodes. It is a bank
concentration diagnostic within the reused policy, with no
interpretation as independent environmental evidence.

The main execution used one BLAS thread. The fixed R1 run took about
0.18 s and the nine-node runs took about 1.4 s each, excluding import,
reusing cached kernels and some shared paths. The separate regression
includes a direct independent finite mixture and exact semi-discrete
CDF reference. The full bounded run takes roughly 10 s on this machine.
Absolute timings are descriptive.

[Machine-readable results, all horizons and integration contrasts](results.json)
