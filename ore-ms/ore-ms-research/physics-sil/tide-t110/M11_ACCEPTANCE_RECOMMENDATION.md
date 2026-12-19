# M11 acceptance recommendation

**T110 disposition B. Keep full M11 acceptance open.**

| Newly established | Remaining acceptance boundary |
| --- | --- |
| Original R1 CPU science replay complete, including the formerly omitted decision CSV. | V09 aggregate transfer remains inconclusive. V11 live timing, overhead and full runtime telemetry remain open. |
| Native WP03 geometric fixture agrees at all non-boundary IDs and within 1.92 μm on the tested rays. | IS07 full projection, pose, timing and independent replay conditions remain. AC02 whole-simulator agreement and AC05 physical approximation evidence remain open. |
| T105 RGB-D geometry, poses and times replayed on the pinned container. | Exact native RGB/stage replay and full IS05 remain open. |
| Native clock root cause resolved; retained ROS clock shows the expected conversion. | Frozen native cadence FAIL. Current ROS startup lacks matching delivery; no fresh 21-epoch or sealed paired geometry/TF receipt exists. |

M11-R1 conditional acceptance is unchanged. INT-17 has a concrete
closure decision: seek Director approval for the narrowly scoped
2 ns adjacent / 30 ns horizon amendment, then require a successful
startup-delivery receipt and one full sealed 21-epoch retest.
Until approval, preserve the frozen exact gate. The request does
not change actual stamps or waive any association requirement.
[Exact proposed wording](INT17_DISPOSITION.md)

Existing compute sufficed for this campaign. If a future retest
needs a Director-submitted workflow, reuse
[AirStack dev](../../../../osmo/workflows/airstack-dev.yaml) with one
assigned GPU, the exact Isaac image/config digests in the manifest,
private scratch, a dedicated localhost ROS domain and pinned inputs.
The checked-in workflow requests 16 CPU cores and 64 GiB memory.
No workflow submission was performed.

M12 HIL remains deferred and M13 unauthorized. T105–T108 remains
closed. T110 authorizes no further live or downstream execution.
