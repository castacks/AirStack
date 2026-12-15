# Interface traceability

| Boundary | Candidate input or output | Frozen counterpart |
| --- | --- | --- |
| E1 latent input | Zero-mean centered state `[A0, Re(A1), Im(A1), ...]`. C00 uses a 64 m period, point variance 1, real DC power 0.2 and positive mode powers 0.25 and 0.15. | M05 centered Gaussian coefficients `[X0, Xc1, Xs1, Xc2, Xs2]` with per-coefficient issue variance 1. [M05 source](../../m05/environment.py) · [M08 configuration](../../m08/config.json) |
| E1 transition | Exact real-state OU, phase speed +1 m/s and C00 rate 1/6 s⁻¹. | Co-moving OU and advected basis; $A_0=\sqrt{w_0}X_0$ and $A_n=\sqrt{w_n}(X_{c,n}-iX_{s,n})e^{-ik_nUt}/2$. [M08 dynamics](../../m08/dynamics.py) |
| E2 marginal transform | Frozen logistic at each matched point. A separate matched point check exercises the frozen physical sample for fixed thermal latent and optical inputs. | Bounded M05 burden, with separate temperature and nonnegative optical maps. [M05 source](../../m05/environment.py) |
| E3 observation inputs | Issue case plus four detector code strings. Realization and split are output keys. | M07 inverse case sets range, material, air, noise, and admissible channels. M06 radiance and detector kernels supply the nonlinear forward response. [M07 forward model](../../m07/forward.py) · [M07 estimate](../../m07/estimate.py) |
| E3 likelihood and weights | Frozen admitted-code log likelihood on the burden grid, interpolated to each trajectory's issue burden. Normalized weights and ESS. | M08 subtracts the maximum log likelihood before exponentiation. The M07 status and M08 ESS rule govern conditioning and fallback. [M08 forecast policy](../../m08/predict.py) |
| E4 path | Fixed origin, positive longitudinal direction, 16 midpoints at $(i+0.5)L/16$. Average the transformed midpoint burden. Forecast range is 10 m. | M08's nonlinear spatial average and frozen RGB/LWIR transmission functions. M07 inverse-case range applies within its own observation model. [M08 dynamics](../../m08/dynamics.py) |
| E5 forecast | Coherent latent trajectories propagated over issue-relative seconds. Reweight once at issue and retain weights across horizons. | Frozen M08 bank plus marginal compression to 128 equally weighted samples per horizon. Joint diagnostics use uncompressed paths and shared weights. [M08 forecast policy](../../m08/predict.py) |
| E6 outputs | Horizons 0, 2, 6, 18 and 48 s. Same status, flags, ESS, and serialized burden samples. | Dimensionless burden and transmission targets, with exact field definitions inherited from M08. [M08 contract](../../m08/contract.py) |

`forecast_adapter` binds the frozen Python forecast function to a private
copy of its global namespace with the candidate bank supplied in place of the
reference bank. This preserves the exact dispatch, guards and output behavior,
and the equivalence test calls the original function independently. It is
coupled to the frozen Python interface. A source change requires rechecking
that dependency. M08's low-amplitude sensitivity keeps the issue variance
fixed and scales only innovations. The adapter follows that convention as
well as the altered-rate sensitivity.
