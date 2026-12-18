# Empirical evaluation and acquisition

The exact EXP-048 Box metadata request returned HTTP 401. Its already
verified manifest exposes exactly 20 frames per stream and excludes
the full source archives. The [publisher download entry](https://sites.google.com/view/multi-spectral-stereo-dataset/download)
requires a survey-gated link. EXP-048's known day image transport is
14.795 GB and the source archives and usable member-targeted route
were absent locally. The original archives exceed the 256 MiB
acquisition cap. Zero source payload bytes were retrieved and no
longer segment was selected. [Acquisition receipt](acquisition.json) ·
[Historical staging inventory](../../../experiments/EXP-048-ms2-day-replication.md)

The accepted T98-R results are unchanged. RGB estimated all 19
adjacent motions and LWIR estimated six of six admitted motions out
of 19 scheduled. The 13 LWIR exclusions are recorded-time exclusions.
No estimation was rerun. In the six common available source intervals,
median reprojection residuals were .164/.172 px (RGB/LWIR), nominal
rotation discrepancies .030°/.035°, and nominal translation
discrepancies .032/.097 m. Matching original stem intervals preserves
the provided reference comparison and does not certify physical
multi-camera synchronization.

Trajectory-level VO, the 100–300-frame evaluation and empirical
atmospheric forecast validation remain unavailable. No V2 or fusion
was executed.
