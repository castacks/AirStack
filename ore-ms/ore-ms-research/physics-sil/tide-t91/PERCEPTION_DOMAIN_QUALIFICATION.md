# Perception domain qualification

| Boundary | Evidence and meaning |
| --- | --- |
| M09 issue | Four scalar R/G/B/LWIR detector codes from one issue, plus case and join keys. Valid interior values are divided by 4095, checkpoint-centered/scaled, and paired with four availability indicators. There is no image or spatial feature input. |
| Frozen checkpoint | Physics-768-901 uses an 8-input, 24-unit tanh network with 10 outputs (466 weights and biases). It emits five horizon-specific logit-burden locations and positive scales. Transmission derives from the frozen optical mapping. The matched control verified these dimensions in RGB, LWIR and joint modes. |
| Domain evidence | Training uses disjoint synthetic realizations, the M07 observation law and fixed M08 dynamics. The physics head uses forecast labels and M08 teacher moments in training. Case guards precede inference. Mask-specific Mahalanobis novelty is a training-distribution warning, with no task-correctness meaning. |
| Spatial candidate | Existing PF1 B01/B02 consume raster contrast and form connected components. A01 uses the actual current proposals and a frozen score-bin qualification map to decide whether to issue a center and probability. M09 supplies neither component nor candidate location. |

The candidate checkpoint would require fitted parameters and held-out
forecast-domain qualification even to reproduce M09's atmospheric outputs
in the T87 domain. Fitting those outputs cannot produce a detector.
A spatial head would be a substantive model extension outside T91. No
checkpoint was fitted or relabeled. Frozen M09 returned `domain_unknown`
on the replayed issue. [M09 data contract](../../m09/DATA_CONTRACT.md) ·
[Architecture](../../m09/SCIENTIFIC_MODEL.md)

The expressly selected T87 raster adapter reuses T88 code conversion and
common support, T89 geometry, and T87 radiometry. The target-present
and target-absent cases have independent plane-derived labels. Qualifying
this software representation does not qualify detector reliability or the
physical camera. Component scores are contrast statistics, and an
unqualified A01 score has no reported correctness probability.
