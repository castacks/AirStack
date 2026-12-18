# T99 bounded protocol

Baseline `0764ac489704b3b71ef9f7fb067a31e04befbdf7`. Acquisition ceiling
256 MiB and 120 s for one targeted longer-segment route. Inspect the
known EXP-048 inventory, existing source pointers and official download
entry. Require source-member targeting and calibration, clocks and poses
for one 100–300-frame interval. No full source archive, authentication
repair or unrelated recovery. If unavailable, preserve the limitation.

Use existing EXP-048 stems 000001, 000004 and 000009, the first three
historically admitted LWIR source-stereo frames. The subset is fixed
from timing availability. Reuse original PNGs and frozen T98-R depth
arrays. Keep the 2 ms stereo screen and existing 30 ms cross-left
diagnostic. Cross-modal projection uses the supplied NIR-to-camera
transforms and nearest projected axial depth per target pixel. Require
the joint timing screen and agreement with native LWIR depth within
max(0.25 m, 5% of axial depth) for provisional common support.
This remains a geometry diagnostic. Timing and same-surface agreement
do not certify exposure or occlusion truth.

Inspect all PNG encoding chunks, source calibration/readme and
publisher acquisition documentation. Apply a recorded image operator
only when its transfer convention is documented. Otherwise report the
blocker and test numerical affine mixing on a controlled normalized
signal using actual admitted paths. The controlled signal is outside
the recorded image domain. Use constant airlight 0.75 with near/far
controls 0.20 and 0.90. Do not add sensor noise.

For ray paths 1–30 m, embed the M05 longitudinal coordinate as local
camera-forward distance, with constant state on transverse planes.
Integrate the logistic field with 16 slant-path midpoint samples,
using the frozen M08 OU and transport parameters at the recorded
RGB-left intervals. Seed 99099. This is a camera-relative slab scenario.
It has common temporal state and makes no fixed world-field claim.
Use the nominal T87 extinction spectrum at scale .008 m⁻¹ per unit
burden, checking all bands and conservative unit burden against
spectral τ ≤.30. Unsupported paths remain masked and unchanged in the
numerical mixing control. Band weights are T87 quadrature weights with
no claim of matching camera spectral responses. Require exact zero
identity, finite bounded output, monotone transmission for controlled
near/far rays, and repeatable OU and transmission results. No new pose
estimation, alternate subset, full atmospheric evaluation or fusion.
