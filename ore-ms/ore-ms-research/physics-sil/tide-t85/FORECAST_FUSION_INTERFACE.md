# Forecast-to-fusion interface and reliability gap

## Actual inputs and decision effects

M08 accepts case, realization, split and four admissible issue codes.
Its CSV supplies `method,horizon_s,status,flags,ess,burden_samples` with
the input keys. Horizons are 0, 2, 6, 18 and 48 issue-relative seconds.
The 128 equal-weight samples approximate each marginal of bounded,
dimensionless burden averaged over 16 midpoints on the frozen longitudinal
10 m ray. `targets` can map them to dimensionless 550 nm and 11 µm
transmission. Quantiles, width and attenuation-event probabilities are
derived summaries. Neither serialized marginal positions nor equal
array indices encode joint trajectories or modality covariance. Native
CSV lacks absolute issue/exposure/arrival times, modality-specific path
and candidate association. Conditioning uses the M07 informed status
and ESS ≥24. An uninformative issue can fall back to the prior. Unsupported
geometry/material/domain/dynamics abstain. A thermal guard can exclude
LWIR from the nominal joint method and retain RGB. [Forecast schema](../../m08/contract.py) · [M08 policy](../../m08/predict.py) · [Optical targets](../../m08/dynamics.py)

T08 v1 admits one fixed-parameter, unflagged nominal conditioned joint
band marginal at +2 s and ESS in [24,2048]. It checks trusted receipt
bindings for clock/reset, candidate ID, modality, path/endpoints/frame
and transform, observation bytes, arrival and exact model/config/payload
digests. Issue exposures must arrive by issue, target time binds to the
decision observation, and forecast arrival precedes target exposure start.
The validator tests consistency and order for submitted evidence. External
sensor authenticity, transfer and path authenticity require independent
custody. [T08 contract](../predictive-interface/README.md)

A01 has no forecast input. It uses B01/B02 center/contrast/support,
valid/rail fractions, registration and sensor ages. Ages of 0–20 ms in
the 2,000 ms fixture and valid support gate modality use; LWIR also
requires registration validity. Separate ridge logistic scores estimate
candidate success under the development labels. Associated pairs are
within 2 px. A01 clips $p_R/(p_R+p_T)$ to [.2,.8] for RGB center weight,
and uses the complement of a Fréchet-clipped joint failure heuristic
$(1-p_R)(1-p_T)+r$ as a ranking score. The shrunken residual $r$ is a
development statistic for the pair stratum. This union-style score is not
by itself the probability that the weighted center is correct. Frozen
development calibration bins map the proposal score to task probability.
A01 uses a calibrated raw cutoff .40. Single eligible proposals can
fall back to their own score. Conflicts require the stronger candidate
to reach .65 with a .20 margin, otherwise A01 abstains. Empty candidates
and unqualified bins also abstain. [Source](../../m10/experiment/model.py) · [Constants](../../m10/experiment/protocol.json) · [Results](../../m10/experiment/RESULTS.md)

T54 consumes one already-issued A01 row with the binding and T08 inputs.
The authored rule withholds at least 64 of 128 samples strictly below .5.
Disabled, missing, stale, invalid and retained contexts pass through
exactly. A withheld decision blanks coordinates and original task
probability. T54 never changes RGB/LWIR reliability, geometric visibility,
proposal coordinates, confidence on a retained row, or fusion weights.
It only changes issuance to abstention. The authored test exercised that
effect; the frozen M08 replay was admitted and retained. There is no
validated downstream navigation effect. [Source](../../m10/forecast-consumer/consume.py) · [Change witness](../../m10/forecast-consumer/evidence/baseline-vs-treatment.diff)

## Minimum calibrated relationship

Use the existing M10 correctness event $Y_a$: a candidate from action $a$
on a feasible target and within the defined center-error tolerance on
the qualified grid. Let $X$ be observation-only current proposal features,
$G$ independently available geometry/admission information, $F$ the
eligible prior forecast, and $Z$ the path/environment and nuisance state
including radiometric and registration uncertainty. The smallest
candidate-level link is a calibrated action-specific probability under
the existing target and path contract,

$$
q_a(X,G,F)=\int P(Y_a=1\mid X,G,Z=z)\,p(z\mid X,G,F)\,dz .
$$

One may estimate $P(Y_a=1\mid X,G,F)$ directly on an independently
calibrated domain if the sample does not support the mechanistic factors.
Condition jointly on reused observations and shared state. Using both
issue-conditioned forecasts and current features as independent likelihoods
can double count evidence. Support, label and nuisance uncertainty must
be specified. Under complete independently established opaque obstruction,
the target surface contribution is zero and the no-feasible-target policy
applies. If the geometry or association is unknown, the corresponding
policy guard applies. Scorer-only truth may never serve as $G$ at inference.
Retain paired residuals or an explicit bound for dependence. The product
of separate marginal success probabilities does not supply fused-center
correctness.

If accepted false output, missed feasible target and abstention have
different costs, define expected loss $R(a)=E[\ell(a,Y,G)\mid X,G,F]$,
minimize over qualified actions plus abstention, and lock safety or
coverage constraints separately. A single posterior correctness threshold
is justified only under an appropriate declared loss and calibration
population. Fallback remains byte-identical current evidence for unavailable
forecast with valid current inputs. When current inputs fail their own
eligibility guard, abstention remains required under the existing contract.
Unknown calibration or support must not be encoded as clear transmission
or as proof of obscuration. The first study can restrict the action set
to retain the same A01 proposal or abstain. A new fusion algorithm is
unnecessary for that comparison. [Risk and calibration literature](TECHNICAL_LITERATURE_REVIEW.md)
