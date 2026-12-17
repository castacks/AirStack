# Classical VO baseline evaluation

**Disposition C.** The CPU fixture establishes reproducible
correspondence and two-view evaluation. The locked classical baseline
failed geometric accuracy in this fixture, including clear images.
Trajectory-level VO and integration into either learned stack remain
unverified.

One 20.2 s run evaluated all 32 independent histories, paired across both
modalities and the three conditions. Every arm detected the capped 200
corners per pair. Maximum spectral optical depth was 0.28927, below the
0.30 limit. Values below are per-pair medians except for pose counts.

| Mode | Condition | FB tracks | Cells /32 | RANSAC fraction | Visible EPE, px | Rotation, ° | Translation direction, ° | Pose returns /32 |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| RGB | Clear | 179 | 32 | .972 | 9.25 | 2.03 | 122.24 | 32 |
| RGB | Fog | 176 | 32 | .966 | 9.25 | 2.18 | 122.94 | 32 |
| RGB | Fog + occlusion | 110.5 | 30 | .850 | 9.12 | 1.56 | 126.25 | 32 |
| LWIR | Clear | 69.5 | 23 | .907 | 11.81 | 3.78 | 75.86 | 32 |
| LWIR | Fog | 72 | 24 | .890 | 11.87 | 3.62 | 108.58 | 32 |
| LWIR | Fog + occlusion | 32.5 | 15.5 | .859 | 15.67 | 3.34 | 85.12 | 32 |

| Mode | Condition | Reference-consistent / visible tracks | Sampson, px | Triangulated reprojection, px | Min/max Jacobian singular value |
| --- | --- | ---: | ---: | ---: | ---: |
| RGB | Clear | 0/5199 | .185 | .130 | .00403 |
| RGB | Fog | 0/5141 | .160 | .114 | .00443 |
| RGB | Fog + occlusion | 0/3125 | .156 | .110 | .00243 |
| LWIR | Clear | 0/2072 | .182 | .128 | .00392 |
| LWIR | Fog | 0/2137 | .222 | .157 | .00496 |
| LWIR | Fog + occlusion | 23/933 | .164 | .115 | .01084 |

Small in-model residuals and broad cell occupancy coexist with incorrect
associations. For the first clear history at each motion sign, the RGB
median horizontal displacement reverses sign relative to the independent
projection. The roughly 9 px error is consistent with wrapping by one
projected period of the dominant wall coating. That diagnostic does not
establish a unique cause. The fixture and algorithm remained locked.
Translation errors are sign-sensitive angles. Metric trajectory error
requires scale and a stateful trajectory.

Fog alone shifted mean forward/backward track counts versus clear by
−2.75 RGB (95% paired CI −3.66 to −1.81) and +2.25 LWIR (+0.91 to +3.69).
The fog-plus-occlusion arm shifted the counts by −69.72 RGB (−71.69 to
−67.78) and −36.72 LWIR (−37.97 to −35.47). These are tracker support
changes below or beyond the respective 10-count reference, separate
from ground-truth consistency. The foreground changes visibility and
the textured content. Each returned pose and its error were retained.

![Classical measured support, independently validated matches and pose errors](geometry-performance.png)

## Forecast diagnostics on the fog-only histories

All 32 issue photometer updates conditioned. M08 reduced 10 m path burden
CRPS from 0.11241 to 0.07202, a 35.9% reduction (95% paired CI 24.0–44.2%).
M08 also reduced matched transmission CRPS for both modalities.

| Endpoint | Mode | R0 | R1 | R2 | Relative R2−R1 [95% CI] |
| --- | --- | ---: | ---: | ---: | --- |
| Transmission CRPS | RGB | .01858 | .02406 | .01543 | −35.9% [−44.3%, −24.1%] |
| Transmission CRPS | LWIR | .01230 | .01592 | .01021 | −35.9% [−44.2%, −24.1%] |
| Mean absolute relative gradient error | RGB | .02851 | .02852 | .02482 | −13.0% [−24.5%, +2.5%] |
| Mean absolute relative gradient error | LWIR | .01909 | .01912 | .01662 | −13.0% [−23.9%, +0.6%] |

For R0, the issue and future atmospheric terms are prior marginals.
R1 carries the issue image gradient forward. R2 scales it by the
ratio of forecast to issue transmission under the matched synthetic
path assumption. Future camera motion, material sampling and noise
all affect image gradients. The gradient intervals include zero.
The count of reference-consistent correspondences was identically zero
in the fog-only arm, so its rank associations and paired differences are
undefined. No incremental geometric predictability is established.

All results concern this synthetic textured scene, exact optics and
classical tracker. Physical calibration remains deferred to M12 HIL
under the [T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**Next action for Director review.** Authorize a separate clear-scene
qualification of a classical matcher on a moving, nonperiodic,
multidepth texture fixture before using geometric success as a forecast
endpoint.
