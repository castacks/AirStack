# M11-SIL-T46 controlled single-GPU PALM replay and Isaac restoration

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `8843c878f` · branch `ore-ms-orb-development`.

| Disposition | Result |
|---|---|
| **A. PALM field transport — PASS** | One sealed T38 execution passed the independent live audit. The audit confirmed three original revisions, 72 exact binary32 node words, all five field-fault rejections, three consumer receipts, two issue seals, and operating-system denial of future-label access across eight Kit update brackets. |
| **B. Isaac restoration — INCOMPLETE** | The original Isaac container and its configuration were restored. The robot desktop and GCS remained running, and fresh ROS streams and server-side WebRTC signaling passed. A fresh 30-second decoded-video observation from the Mac client is pending. |

## Baseline and GPU handoff

OSMO `airstack-dev-354` mapped this workspace to
`GPU-ac1e0f30-a545-f937-d2f4-d3d85e2adc5e`. The supervisor measured 7,013 s
of workflow life remaining immediately before shutdown. The user attested
to 30 uninterrupted seconds of live video on the current WebRTC connection.
The baseline also received advancing clock, both RGB and depth streams,
CameraInfo, and raw LiDAR. GPU inventory showed only Isaac Kit PID 3932
on the workspace GPU. The separate worker reported no running GPU process
in its own namespace and was left idle.

The restoration handler was armed before stopping the original Isaac
container `dd420365995263ab941b06770a3c40f65375e8af7724ce4661911f9b635f470b`
by ID. An initial guard compared raw Docker mount list order and
aborted before shutdown. A normalized comparison confirmed identical
mounts and settings. The targeted stop obtained `exited 0` and Kit PID
3932 disappeared. Two idle samples reported 48,401 MiB free, up from
45,217 MiB, with no GPU process. The robot and GCS snapshots matched
their operating baselines. [T44 runbook](T44_SINGLE_GPU_READINESS.md)

## Sealed live result

- The staged source passed all 11 checks against seal
  `07e6ac2738c236826e1ee9e2ce7f0241a4bc31707cec5aabc430d33e64074bcc`.
  The unchanged T37 launcher passed the post-stop configuration preflight.
  Its live invocation used the pinned Isaac Sim 5.1 image and the same
  workspace GPU UUID. There was one replay invocation.
- The worker ran from `19:21:51.405Z` to `19:22:03.611Z` and exited 0
  without OOM. Its observed per-process memory reached 555 MiB across
  the 2-second inventory samples. The worker checked unchanged inputs
  and the launcher verified the durable trace marker and removed the
  worker.
- The auditor verified live Kit update and stage evidence, exact field
  bytes at consumer ingress, receipt hashes and issue order. The fault
  outcomes were stale revision → revision order, mixed and swapped fields
  → payload identity, misaligned field → coordinates, and missing field
  → field roster. All five faulty attempts stopped before consumer ingress.
- The trace SHA-256 was
  `0aa5aac815eb77f235c8f76bae1e7c0457757f64594f1a331006812f3482c886`.
  A separate offline readback using the sealed auditor reproduced the
  launcher's summary byte for byte. [T38 contract](README.md) ·
  [T37 audit implementation](../palm-replay-adapter/audit.py)

## Isaac restoration

After the worker was removed, two snapshots again showed 48,401 MiB free
and no GPU processes. Docker started the original Isaac container at
`19:22:08.447Z`, with the same image, mounts, command, restart policy and
port bindings. The robot and GCS preserved IDs, start times, images,
restart counts and running states. Kit PID 44262 returned on the assigned
GPU. At 19:22:30 UTC the signaling listener accepted a connection on TCP
49100 and the UDP 49099 binding was present.

The post-start 30-second ROS window began at `19:22:34.684Z` and recorded
1,327 advancing clock samples, 1,287/1,291 RGB messages with 1,254 exact
stereo pairs, 1,326 CameraInfo samples per side, 1,304/1,276 left/right
depth images, and 442 raw LiDAR clouds. All required sensor streams had
advancing stamps. The startup clock epoch had restarted. Timestamp-specific
`map` TF remained unavailable in both captures. Client-side video
verification was requested after restart.

## Evidence and scientific scope

The original worker log and trace, the independent audit and readback,
configuration and GPU observations, both ROS captures, snapshots, and
client observation record are retained outside Git under
`/root/ore-ms-artifacts/t46/`. The evidence manifest SHA-256 is
`9bb0bf8a43ff159c72a27606a799c8c237d698586c3042ac10959022ddb046f4`.

T46 establishes live transport of the sealed PALM fixture and independent
test-consumer observation after witnessed Kit updates. Atmospheric
world-model validation, physical forecast skill and improvements in
multispectral perception remain outside this result. T34 remains **HOLD**,
the T35 forecast route stays closed, M11-R1 retains conditional acceptance,
V09/V11 remain **INCONCLUSIVE**, R4 cadence remains **FAIL**, and INT-17
remains **OPEN/HOLD**. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
