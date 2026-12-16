# Forecasting capability matrix

| Quantity | Currently supported scope | Qualification |
| --- | --- | --- |
| Spectral latent state and stochastic transition | Finite periodic longitudinal real field, with positive harmonics, their conjugates and the forced real DC | Exact OU update and innovation covariance conditioned on chosen model and parameters |
| Spatial–temporal covariance | Stationary prescribed spectral powers, declared advection, sign-aware point and ray kernels | Closed form under the diagonal stationary law |
| Point and finite ray-average or ray-integral distributions | Signed latent field, Gaussian prior or linear Gaussian posterior | Analytical moments and intervals in scalar or scalar-metre units |
| Nonlinear path burden and transmission | Frozen logistic midpoint average and frozen synthetic coefficients | Weighted trajectory forecast for dimensionless burden and synthetic direct transmission |
| Nonlinear issue conditioning and multi-horizon forecasts | Frozen M07 admitted-code likelihood, M08 guard and marginal compression in matched synthetic interface | Single issue informs burden under the modeled nuisance case |
| Joint forecast covariance | Analytical linear-state forecast or weighted coherent nonlinear paths | Serialized M08 marginals carry only horizon-wise distributions |
| Parameter-marginalized distributions and set envelopes | Explicit illustrative parameter weights or evaluated admissible nodes | Pooled CDF for mixture quantiles. Set envelope reports node-wise ranges. |
| Predictive uncertainty decomposition | Within-node process and state uncertainty plus between-node conditional mean covariance | Verified conditional mathematical identity, sensitive to the parameter law |

The engine establishes environmental burden forecast behavior in a
controlled longitudinal model. Physically calibrated extinction,
validated atmospheric parameters, empirical forecast superiority,
calibrated RGB–thermal sensor prediction, and improved perception or
fusion all require separate evidence. The synthetic transmission mapping
does not qualify physical RGB/LWIR radiance, detector calibration,
visibility or task performance. [Independent evidence](INDEPENDENT_EVIDENCE_REQUIREMENTS.md)
