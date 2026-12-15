# Prospective observation requirements

The comparison uses centered point or ray average observations with the
same six timestamps, known phase speed and shared normalized noise model.
The 10 m ray spans 0–10 m, the point is at 5 m, and the 4 and 24 m rays
share that center. The 24 m ideal path spans −7 to 17 m in the periodic
coordinate. Its geometry and usability would need independent qualification.

| Geometry | Squared transfer for harmonics 1–4 by added channel | Rank | Fisher condition | Scaled SE for λ₀ / β / α | Corr λ₀–β | Corr β–α |
| --- | --- | ---: | ---: | --- | ---: | ---: |
| 10 m | .922 / .717 / .457 / .221 | 3 | 150 | .842 / 1.881 / .458 | −.971 | .041 |
| Point + 10 m | 1 / 1 / 1 / 1 | 3 | 150 | .432 / .848 / .078 | −.911 | −.172 |
| 4 + 10 m | .987 / .950 / .890 / .811 | 3 | 137 | .472 / .952 / .091 | −.925 | −.141 |
| 10 + 24 m | .615 / .090 / .012 / .045 | 3 | 69 | .269 / .583 / .080 | −.837 | −.318 |

The table uses normalized SD 0.15, within-time correlation 0.5, and a
known noise scale. The largest uncertainty of the single ray is the rate
tradeoff. The long companion ray filters out much of the higher-mode
variance and emphasizes the slow contribution. The short companion and
point preserve higher-mode power. The 10+24 m condition yields the
strongest rate separation overall. Both rate and redistribution columns
are locally full-rank across the declared lags, including for the single
ray. Rank alone misses the single-ray uncertainty.

| Geometry | β scaled SE, SD .15 and ρ 0 | SD .15 and ρ .5 | SD .30 and ρ 0 | SD .30 and ρ .5 |
| --- | ---: | ---: | ---: | ---: |
| 10 m | 1.881 | 1.881 | 2.101 | 2.101 |
| Point + 10 m | 1.022 | .848 | 1.463 | 1.304 |
| 4 + 10 m | 1.143 | .952 | 1.569 | 1.440 |
| 10 + 24 m | .668 | .583 | 1.047 | .844 |

The correlated scenario models a shared error component on overlapping
support, independent over time. Positive correlation lowers noise in
the difference channel at fixed marginal SD while increasing common
noise. The apparent precision gain depends on that structure. Estimating
log noise scale as an extra nuisance increases the low-noise correlated
single-ray β bound to 2.489 and the 10+24 m bound to .603. A real sensor
can have different variance, correlation, or time dependence. Measure
both channels' error covariance and geometry independently.

Amplitude cannot create information when units and noise are transformed
consistently. Multiplying averages by their lengths transforms covariance,
derivatives and additive error covariance together. The whitened Fisher
results are invariant under this diagonal rescaling. Holding integral
noise numerically fixed while increasing path length would instead change
the assumed normalized signal-to-noise ratio.

Under the declared local bound, two observations per timestamp are the
smallest tested geometry that can resolve the parameter scales. A point
plus 10 m, or a 4 m plus 10 m ray where both measurements must be finite,
clears the threshold only in the low-noise correlated case. The 10+24 m
pair clears it there and under low-noise independent errors, as well as
under high-noise correlated errors. It misses narrowly under high-noise
independent errors. Under the correlated reference design it is also
the only tested pair whose C11 near-optimal grid set excludes β=0.
These findings are conditional on the six lags and 64 independent blocks.
They supply future RGB–thermal/M12 requirements for temporal coverage,
spectrally distinct support, and qualified noise covariance. A single
frozen M07 issue supplies no rate information and neither an independent
point nor a second calibrated path. No field acquisition is implied.
