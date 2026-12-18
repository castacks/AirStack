# Semi-synthetic feasibility

## Encoding and qualification

| Modality | Observed source | Operator status |
| --- | --- | --- |
| RGB | 40 truecolor 8-bit PNGs. IHDR, IDAT and IEND only. No sRGB, gamma, chromaticity or ICC record. The inspected source readme and publisher records describe rectification and crop. They do not identify a camera transfer, exposure or gain. | Withheld. A recorded RGB linearization and inverse transfer could not be established. No sRGB assumption or physical radiance claim. |
| LWIR | 40 grayscale 16-bit PNGs. The publisher identifies the values as raw thermal sensor values. Code-to-radiance transfer, gain, offsets, exposure conditions and processing history remain unavailable. | Withheld. The raw-code label and bit depth do not establish a stable radiometric transfer. No declaration of AGC display encoding or arbitrary code attenuation. |

Original PNG properties and CRCs were checked directly. Source
documentation: [data format](https://sites.google.com/view/multi-spectral-stereo-dataset/data-format)
and [sensor setup](https://sites.google.com/view/multi-spectral-stereo-dataset/setup).

## Geometry and controlled transport

| Stem | RGB valid axial → supported slant | LWIR valid axial → supported slant | Provisional cross-modal support |
| --- | ---: | ---: | ---: |
| 000001 | 348,797 → 200,215 | 107,232 → 72,298 | 0 |
| 000004 | 352,876 → 201,460 | 109,328 → 74,624 | 6,076 |
| 000009 | 354,885 → 205,216 | 109,038 → 75,341 | 0 |

All six depth files match frozen T98-R hashes and validity counts.
Slant is axial depth times the norm of the unnormalized pinhole ray.
The 6,076 provisional pixels passed the recorded-time and native-depth
agreement screens after nearest-depth projection. No transferred
depth was used to fill missing or occluded native support. Invalid
depth and paths beyond the frozen 1–30 m interval remain unsupported.

The camera-relative slab maps the longitudinal coordinate to camera
forward distance. Existing M05 modes and M08 OU updates evolve one
seeded state at reported frame times. This embeds a longitudinal
field constant across transverse planes. It does not represent
world-locked turbulence or imply physical consistency under camera motion.

At unit burden the spectral τ ceiling was **0.24282**. The realized
maximum was **0.16019**. The first frame's red-band center-ray
transmission declined from **0.9930 at 1 m** to **0.8651 at 30 m**;
LWIR declined from **0.9955** to **0.9126**. The largest adjacent
change at a fixed witness path was **.01109** over the selected
0.800 s interval. Identical seeds and clock intervals reproduce the
OU states. These are spectral-operator controls.

The normalized signal witness mixes `I + (1−T)(A−I)`, with
`A=.75` and fixed dark/bright controls. The output approaches
airlight from the correct side, stays bounded without clipping, and
preserves invalid locations and exact unit-transmission identity.
Zero-depth spectral transmission agrees with one to 1e−14.
Band averages use T87 quadrature weights and assumed gray airlight
in the witness. No camera-specific spectral response or encoding
was inferred. No re-encoding of recorded pixels or added sensor
noise occurred, so existing sensor noise was not counted twice.

![Path support and numerical transport witness](path-feasibility.png)

The path and temporal state construction is executable. Predictive
evaluation on augmented recorded images remains gated by modality
transfer identification and time/frame qualification. No physical
calibration or empirical atmospheric validation was performed.
Physical calibration remains deferred under the
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**Next action for Director review.** Obtain the source camera encoding
and exposure/gain metadata for this MS² sequence, including the LWIR
code-to-signal transfer, before interpreting augmentation of the
recorded images.
