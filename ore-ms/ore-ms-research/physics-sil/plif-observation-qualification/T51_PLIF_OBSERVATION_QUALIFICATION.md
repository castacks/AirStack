# M11-SIL-T51 wind-tunnel PLIF observation qualification

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 · predecessor
`c13688651` · branch `ore-ms-orb-development`.

**OBSERVATION OPERATOR NOT QUALIFIED.** The two native PLIF records are
valid repeated measurements of source-normalized acetone fluorescence
over finite regions. A same-frame ROI order test can cancel the common
source multiplier and can survive spatial averaging under a
reflection-equivariant operator. The retained evidence does not
establish that the two ROI responses have that property, so no
scientific endpoint was scored. [T49 acquisition and hashes](../public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json)

## Native observations and run independence

The v2 data dictionary identifies `r56` and `r59` as two repetitions
of center placement C, nominal tunnel speed 10 cm/s, with the same
acetone source configuration. The paper reports a tunnel flush before
each measurement and discarding the first 500 images (25 s) after
source onset. The two distinct files and nonoverlapping recorded time
labels support separate acquisitions. The labels do not establish UTC
acquisition times, and the shared tunnel, instrument and processing
can carry systematic errors across both runs. Comparable nominal
conditions do not establish identical instantaneous flow or exact
head-specific response.

| Run | First–last native timestamp labels | Native frames / CSV rows | Native step min / median / max (ms) | Elapsed span (s) |
|---|---|---:|---:|---:|
| r56 | 01:12:00.345447–01:16:35.299121 | 5,500 / 274,965 | 48.969 / 49.998 / 51.015 | 274.953674 |
| r59 | 01:53:18.882351–01:57:53.836024 | 5,500 / 274,965 | 48.974 / 49.998 / 51.024 | 274.953673 |

Each record contains four finite PLIF values at every flagged row and
none in the measured PLIF columns at unflagged rows. No native elapsed
step exceeds 1.5 times its within-run median. Three exact zero entries
remain in the measured columns (r56 C and D, r59 C). The CSV has no
PLIF censoring flag, so these zeros establish neither a tracer-free
frame nor an optical clip. The audit selected `plif_image=true` and
read `plif_A` through `plif_D` only. The nominal 20 Hz cadence refers
to measured, trigger-aligned frames. The 1 kHz e-nose time base and
PCHIP fields provide no additional PLIF observations. In any later
test, the run is the replication unit and temporal dependence remains
within each run. Two repeats do not by themselves support a general
between-run validation claim.

## Observation operator

The native CSV columns are dimensionless spatial averages of processed
fluorescence-derived acetone estimates over four rectangular regions
mapped to the e-nose housings. The December v2 dictionary corrects the
preprint's zone labels. A is sensors 5–7, B is 1–3, C is 8, and D is 4.
The MOx channels, their saturation flags, and their heater and
environmental variables are separate from the optical measurement.

The documented pixel pipeline separates the two alternating laser
heads, subtracts a no-tracer background, divides by a
background-corrected homogeneous flat field, and uses an
instantaneous source-intensity coefficient from the injector region
to normalize each shot. Geometric unwarping, a 7 × 7 spatial median
filter, cropping, and ROI means produce the recorded support. The
HDF5 description lists separate backgrounds and flat fields,
spatial coordinate grids, timing, and an interpolation mask around
sensor edges. Those per-run fields are absent from the acquired CSVs.
The paper's out-of-plume noise estimate and average SNR above 30 at
the sensor locations do not bound differential A/B offset, response,
noise symmetry, or censoring on each head at the order decision
boundary. The CSV has no per-frame head or source-coefficient column.
Nominal alternation is documented. Its realized phase and calibration
residuals were not verified. [Descriptor, methods and technical validation](https://arxiv.org/html/2604.19626v1) · [December v2 dictionary](https://www.research-collection.ethz.ch/bitstreams/565746f1-a7c1-4f49-9fba-ef9a59036673/download)

| Candidate property | What survives | Why it cannot be scored as an M05 result here |
|---|---|---|
| Pointwise Gaussian copula under a monotone map | A fixed strictly increasing scalar map preserves point ranks. | A mean of multiple logistic-transformed latent values is generally not a monotone map of one Gaussian variable. Pixel correction, spatial median processing and housing ROI aggregation change support. The T49/T50 point-copula implication does not transfer to these ROI values. |
| Temporal ranks or tail persistence of one ROI | A fixed positive scale preserves that ROI's ranks across frames. | A frame-dependent common normalization can reverse temporal order. For example, values 1 and 2 become 1 and 0.5 under denominators 1 and 4. Calibration may remove illumination variation, but the retained data cannot independently establish that it preserves the tracer ordering. |
| Same-frame A/B order under central reflection | A positive multiplier shared between A and B cancels from their order. A fixed median and normalized weighted means preserve complement symmetry for bounded input of the form `B → 1−B`. | The missing evidence is the mapping of the same latent reflection to a sign flip of the measured A/B contrast. Different residual offsets, sensitivity near the threshold, masks, head-specific response or asymmetric differential noise can break this symmetry while the latent field remains Gaussian. |

## Exact conditional comparison and failed gate

Select the same-frame A/B order contrast as the candidate, with no
numerical score computed. In the centered stationary M05 case, for
any finite collection of latent nodes the law of `F` equals that of
`−F`. The pointwise logistic obeys `B(−F)=1−B(F)`. If the two
measurement paths take that reflection to complement signals about a
**common** level, their difference changes sign. A common positive
shot factor cancels and a fixed median and fixed normalized ROI
means preserve the complement. In a contrast written as
`D = G(Δ + E)` with `G > 0`, `Δ` is the ideal contrast and `E`
is the differential measurement residual in the same pre-gain units.
The sign is symmetric if the joint law of `(Δ,E)` is unchanged by
simultaneously negating both terms conditional on laser head. The
resulting testable implication would be
`Pr(PLIF_A > PLIF_B | unequal, head) = 1/2`, evaluated per run on
native simultaneous frames. Its units are a probability difference
from one half. It requires neither pointwise Gaussian copula at the
ROI nor a path radiance prediction. It targets one central-reflection
implication and would not identify all Gaussian alternatives.

The exact missing prerequisite is **qualification of the relative A/B
response to a common tracer reference, conditional on laser head**.
An admissible packet would bind the two ROI footprints, interpolation
masks and head IDs to both records, and provide head-specific no-tracer
and homogeneous-response calibration plus a paired residual or
censoring check at the A/B order boundary. These records must justify
a common center and reflection-equivariant tracer-to-contrast map,
or bound departures enough to separate measurement-induced order
asymmetry from latent asymmetry. Absolute optical-burden calibration
is unnecessary for this narrow order comparison. No fit to the two
tracer records can substitute for that independent operator evidence.
No sample selection, time-block inference or threshold for a scientific
verdict was applied.

## Evidence and scope

The native roster and timebase were independently audited. An AWK
scan reconstructed both frame rosters byte for byte from the original
v2 files. A separate calculation parsed the native labels as integer
microseconds and agreed with the elapsed-column cadence and spans.
Both CSV SHA-256s match the T49 acquisition and the two dictionary MD5s
match the publisher records. Qualification and audit code, native
rosters, identities and hashes are retained outside Git in
`/root/ore-ms-artifacts/t51/`. The checked manifest SHA-256 is
`dbe16668f54ffadf1a8eacae7498b0e7c6643fdc9cc26a66a859ed3c66bc4f9d`.

The candidate comparison maps to WP04/V02/V06, M05-R01/R02 and
M05-R06 (Gaussian structure, spatial support and realization accounting).
WP05/V02/V07, M05-R05 and M06-R01/R02 (INT-09–INT-12 and PHY-22) retain
the observation-operator gap. The current data qualify measured PLIF
tracer observations at native cadence. They carry no independent
M05 structural verdict, atmospheric optical calibration, M08 forecast
skill, or RGB/LWIR performance result. T47 and T34 remain on hold, T35
remains closed, and the T50 and M11 acceptance dispositions remain.
[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
