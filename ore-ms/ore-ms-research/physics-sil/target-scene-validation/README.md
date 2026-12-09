# M11-SIL-T58 Isaac target scene and independent reference

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `b18849a7d` ·
[T57 design freeze](../fusion-propagation/t57-design/README.md).

**SCENE VALIDATION PASS — SENSOR GAP.** The existing Isaac Sim runtime
rendered the target-present and target-absent conditions. Standalone USD
inspection projected target support and axial depth independently from
the rendered buffers. **LWIR UNQUALIFIED.** The M10 admission check
refused the input before A01 or T54 execution.

## Scene and runtime

| Item | Executed setup |
|---|---|
| Isaac runtime | Existing `isaac-sim-livestream` container, image ID `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. The separate bounded headless process reported Isaac Sim `5.1.0-rc.19+release.26219.9c81211b.gl` and OpenUSD 24.05. Container, robot desktop and GCS PID/start/restart snapshots matched. |
| Common stage | [Common USD](common.usda) references the [existing camera](../fresh-geometry/stage.usda) and adds a neutral emissive backdrop at world Y = 20 m. It keeps the camera projection and pose and extends the far clipping plane to 25 m for the backdrop. Both conditions use the same common scene, camera, exposure setup and 33×25 render-product resolution. |
| Condition A | [Present USD](present.usda) composes the original static quad mesh as the active `/World/ReceiptTarget` prim. Its surveyed geometric center is `[0,15,1]` m, viewed front-on at axial distance 15 m. The inherited transform, vertex coordinates and material are inspectable. |
| Condition B | [Absent USD](absent.usda) composes the same base with no target prim. The audit checks that the other visible geometry and the entire camera record agree with A. |
| Native outputs | Lossless NPY capture of the Replicator RGB annotator's uint8 RGBA, float32 `distance_to_image_plane` in metres and uint32 `instance_id_segmentation` with its native ID-to-path map. The RGBA and depth products are simulation outputs with their stated semantics. |

The capture uses the installed Isaac headless entry point with an isolated
portable app root and the established Replicator writer and completion
interfaces. It neither stops nor reconfigures the operational scene.
The first invocation stopped before Kit startup because a reused helper's
recorder module was missing from its import path. The import was corrected
and the failed log was retained. No alternate GPU setup was used.
[NVIDIA Isaac Sim 5.1 camera annotation API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.sensors.camera/docs/index.html) ·
[NVIDIA Replicator writer API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.replicator.writers/docs/index.html)

## Independent ground truth and verification

A separate CPU process opens the composed authored USD with OpenUSD.
It reads world transforms, mesh vertices, visibility, camera aperture,
focal length, resolution and clipping. It intersects every optical pixel
center ray with the visible scene quads and predicts the nearest hit on
the projection grid. It reads no RGB, depth, instance-ID output, proposed
detection or truth derived from an algorithm. The geometry convention is
the existing center-indexed 33×25 grid with `fx=fy=20` pixels and center
`(16,12)`. The resulting reference store includes independent presence,
absence, target world transform, projected support and per-pixel axial
depth.

The separate auditor binds that reference to the actual capture through
the composed layer hashes and camera metadata. Every packet independently
agrees with the writer graph attachment, packet camera, the dispatcher
and a matching native completion event in its recorded monotonic
bracket. The three sensor arrays share one increasing native reference
per frame and have immutable digests. These are renderer references and
observed callback/writer times. They do not establish exact physical
exposures, a 10 m M08 path, a forecast receipt or R4 cadence.

| Scene | Native frames | Target support and center | Per-frame path agreement | Maximum axial depth error | Center RGB |
|---|---:|---|---:|---:|---|
| Present | 5 | 25 pixels, `(16,12)` | 825/825 | 1.91 µm | `[227,129,59]` |
| Absent | 5 | 0 pixels, no center | 825/825 | 1.91 µm | `[112,112,112]` |

The 1 mm depth verification bound is used here for axial depth.
The original 825-pixel support and prior M04 slant-range criteria
remain in their original scopes. The depth and instance arrays replay
byte-for-byte across the five fresh captures within each condition.
The RGB center is stable and differs between conditions. Present-scene
RGB varies at edges across subframes, so RGB byte determinism is not
required or claimed. A second fresh Isaac execution reproduced all
20 corresponding depth and instance-ID files. Eight of ten RGB files
matched exactly across runs. An independent process rejected three controls
using actual recorded packets with a swapped scene product, a stale
packet, and the wrong render bracket. [Capture](capture.py) ·
[USD reference](truth.py) · [Independent audit](audit.py) · [Executed verification](evidence/verification.json) ·
[Cross-run replay](evidence/fresh-replay.json)

## M10 boundary and label isolation

**LWIR UNQUALIFIED.** The installed and exercised capture path provided
one RGB camera product with depth and instance annotation. The existing
Isaac qualification inventory did not establish a native or independently
calibrated LWIR image path in this runtime. None of the three captured
arrays is a thermal observation. The matched annotations are from one
RGB product and do not establish RGB-to-LWIR registration.

The frozen PF1 input contract requires aligned `uint16[N,25,33,4]`
detector codes (R, G, B, LWIR), separate valid/rail masks, and qualified
registration and timing metadata. This run supplies native 8-bit RGBA
with no validated conversion to the frozen RGB detector-code domain,
and no qualified LWIR channel, mask, or registered timestamp. A fourth
RGBA channel, simulator depth, instance-ID map or grayscale copy cannot
satisfy it. Sensor-only preflight returned `REFUSED` with independent
LWIR, registration and detector-transfer reasons. The launcher records
this refusal before computing the separate USD truth. The truth stays
outside the sensor packet and is opened only by the verifier. No
inference process, A01 decision file, T54 parity run, or perception
score was produced. [Admission check](qualify_m10.py) ·
[Frozen M10 observation contract](../../m10/preflight/TASK_CORPUS_CONTRACT.md) ·
[Isolation entry point](../../m10/experiment/isolate.py)

## Execute and verify

The launcher run is retained under `/root/ore-ms-artifacts/t58.ueuWE3/`
with 30 native arrays, witnesses, an independent USD reference and the
full audit. Its raw manifest SHA-256 is
`c796be852a32da8ec49a06a3f7e13f308cecf49002882bf7f4eaadd6beb17f55`.
[Raw evidence manifest](evidence/CAPTURE_SHA256SUMS.txt)

From this directory on the existing AirStack workflow:

```sh
./run.sh /root/ore-ms-artifacts
# With the printed Host evidence directory:
(cd "$out" && sha256sum -c SHA256SUMS.txt)
# Offline audit replay using a local Python with NumPy:
python3 -B audit.py "$out/capture" "$out/m10-admission.json" < "$out/truth.json" \
  | cmp - "$out/verification.json"
```

The launcher uses the already running Isaac container, private temporary
capture paths and bounded execution. It copies raw scene records and
buffers to the host evidence root and uses a separate CPU USD process
and verifier. The manifest pins the exact original geometry, helper
sources, capture code and scripts. A fresh execution will have its own
native render references, process times and RGB edge samples.
[Source and fixture hashes](SOURCE_SHA256SUMS.txt)

WP03/V02/V05 covers scene/camera geometry and independent projection
(M04-R01–R03, INT-08). WP05/V02/V07 covers native observation and
path provenance (INT-09–INT-12). WP07/V05/V09/V10 covers the
INT-16 sensor input gate only. M11's scoped conditional acceptance,
INT-17 OPEN/HOLD, R4 cadence FAIL, and V09/V11 INCONCLUSIVE remain in
force. T47/T34 remain HOLD, T35 is closed, T50 remains INCONCLUSIVE,
T51/T52 retain the PLIF qualification limit and T54 retains CONTRACT
PASS. This scene run leaves the T57 physical paired experiment pending.
[M11 status](../../M11_SCIENTIFIC_STATUS.md) ·
[Traceability register](../../m11/REQUIREMENTS_TRACEABILITY.csv)
