# Temporal and reference qualification

Rechecked all 80 original PNG identities and four integer-nanosecond
clock series against the recovered manifest. All clocks increase
strictly over the 20 original stems. The unchanged 2 ms diagnostic
admits 20 RGB and six LWIR source stereo frames. Three of 20 satisfy
both stereo gates and the 30 ms cross-left gate. These are
recorded-time dispositions. Exact physical exposure association
remains unverified.

| Feasibility stem | RGB R−L, ms | LWIR R−L, ms | LWIR−RGB left, ms | Joint diagnostic |
| --- | ---: | ---: | ---: | --- |
| 000001 | +.055 | +.169 | −34.609 | Outside |
| 000004 | +.056 | −1.944 | +27.525 | Inside |
| 000009 | +.055 | −.732 | −36.503 | Outside |

Intrinsics and directed lateral baselines are inherited from the
source rectified model. The rechecked cross-camera transform composes
the two supplied NIR-left-to-camera matrices, converting millimeters
to meters. Provisional cross-modal depth uses nearest-z projection
and a native-depth agreement check. Physical simultaneity, alignment
accuracy and true occlusion remain unverified.

There was no pose interpolation, timing fit or reference-pose use in
atmospheric construction. The accepted T98-R pose comparison uses the
nominal supplied camera-to-initial interpretation and independently
checked matrix composition. Reference export and exposure frame
binding remain qualified. [T98-R baseline](../tide-t98/EMPIRICAL_VO_BASELINE.md)
