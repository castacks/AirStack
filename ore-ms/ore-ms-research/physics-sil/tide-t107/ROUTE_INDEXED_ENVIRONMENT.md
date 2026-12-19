# Route-indexed observation environment

Use the local or verified Box copy of the [T105 capture](../tide-t105/README.md).
The runner verifies the archive digest and every observation digest.
The route contains exactly the 121 synchronized 640×480 RGB/depth
viewpoints. The recorded T105 timestamps are provenance for the clean
trajectory. T107 acquires the original viewpoints at navigation times
using a separate fixed 100 ms decision clock.

The positive clean-stride checks use the unchanged T106 RGB-D graph
and feature settings. Stride 1, 2 and 3 returned 121, 61 and 41 estimates
over the full route, respectively, with 100% adjacent factor
availability. Median adjacent inliers were 257.5, 242.5 and 229.
All three strictly positive actions qualified and N0 remained fixed
at stride 2. Faster acquisition traverses more route per tick at a
measured cost in adjacent support and coverage. All strategies can
complete within 15 s, even with the maximum 12 holds at stride 1.

The same T87 spectral guard is evaluated before comparative inference
using a conservative range and burden bound across every admitted
viewpoint/time combination. Arrival-time synthesis uses stored positive
finite optical-axis depth converted to slant range. The clean simulated
metric depth stays operational. Only RGB is degraded under the assumed
L1 encoding, and unsupported paths preserve the recorded codes.

No new imagery is rendered or interpolated. Retention uses the frozen
non-predictive T106 P0 rule, with four resident keyframes and an
incoming processing slot. The estimator uses consecutive acquisition
IDs rather than motion ticks. It therefore sees neither duplicate
images nor artificial motion factors during holds. The issue-time
packet continues on the mission clock. Detector random draws depend
only on history and tick, so aligned arm decisions see the same packet.

The route-index controller and RGB-D estimator can be replayed offline.
The environment has no continuous dynamics, actuation, feasibility
model, live Isaac loop or physically calibrated sensor transfer.
