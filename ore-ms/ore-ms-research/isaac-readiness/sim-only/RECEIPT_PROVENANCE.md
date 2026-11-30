# M11 R4 receipt scene and robot image provenance

30 November 2026 UTC. **Scene disposition is EXISTING.** The R4 receipt uses the repository's self-contained 10 m USD pinned by the original capture manifest and retained live diagnostics. No generated candidate or additional scientific geometry design is required. [Source USD](../../static-isaac-capture-r1/input/stage.usda) · [Original manifest](../../static-isaac-capture-r1/input.sha256) · [Frozen receipt protocol](../../STATIC_ISAAC_GEOMETRY_RECEIPT_R1.md) · [Machine-readable provenance](receipt-scene-provenance.json)

| Input | SHA-256 and dependency |
| --- | --- |
| `stage.usda` at `ce0f24007fba8003751ac89c28b3f42e438db786` | `a6664a3bd426d28a6c958b046901e3b3fd9656909700ad3dfb9bb43e198fd6f7`. The source declares no external assets or layer arcs. |
| Frozen `fixture.json` | `156257ded54d3cef83626eb3178ec9fb032843ffc0cb24f4a708e95a5e16506e`. Matches the archived fixture byte-for-byte and supplies camera dimensions, survey and timing constants. |

For an authorized receipt run, copy those exact files by name into the isolated scratch input mounted at `/capture-input`. For example, from the research directory with an existing scratch input path in `$capture_input`:

```bash
install -m 0444 static-isaac-capture-r1/input/stage.usda "$capture_input/stage.usda"
install -m 0444 static-isaac-receipt/fixture.json "$capture_input/fixture.json"
awk '$2 == "stage.usda" || $2 == "fixture.json"' static-isaac-capture-r1/input.sha256 |
  (cd "$capture_input" && sha256sum -c)
```

Use the current R4 exporter and independently pinned capture lock. The exporter positions the same plane at offsets of −5 m and +5 m along stage Y for the 5 m and 15 m controls, then restores zero offset for both 10 m endpoints. Static source inspection confirmed metre scale, Z up, camera origin and orientation, 33 × 25 intrinsics, target winding and both pixel intersections at all three ranges. The R1 hashes, seven frozen receipt tests and ten R4 camera tests passed. Live controls were previously measured, and a live sealed receipt still needs the native association and exact clock sequence. [R4 controls](../../STATIC_ISAAC_GEOMETRY_RETRY_R4.md) · [Sealed capture](../../STATIC_ISAAC_SEALED_GEOMETRY_CAPTURE_R4.md)

The desktop simulation overlay expects a separate local Pegasus scene and its asset closure. The frozen receipt uses a stage with one camera and one renderable target. Staging it as the desktop scene would allow the Pegasus launch to add geometry outside that contract. The mesh and fixture manifest solve the scientific input, while the desktop asset approval is a separate dependency for a full AirStack boot. [Simulation overlay](REPORT.md)

**Robot image identity remains unresolved.** A fresh metadata-only query of the AirLab Harbor artifact API returned HTTP 404 `NOT_FOUND` for `v0.20.8_robot-x86-64_dev`. The same repository returned HTTP 200 for `v0.20.8_gcs`. The prior local robot config record lacks a registry manifest binding. The immutable `f2c7bce4…` image and config `3d8fa569…` are recorded for the separately tested 0.20.7 reuse case. The missing authority is a maintainer-approved Linux/amd64 distribution manifest and configuration digest for the required 0.20.8 robot artifact, or explicit approval to use that earlier exact pair under the current simulation-only scope. No image was pulled or built. [AirLab artifact lookup](https://airlab-docker.andrew.cmu.edu/api/v2.0/projects/airstack/repositories/airstack/artifacts/v0.20.8_robot-x86-64_dev) · [Prior robot evidence](../robot-image-remediation/DIAGNOSTIC_REPORT.md) · [Earlier reuse pair](../robot-image-reuse/CONTROLLED_TEST_R2_HANDOFF.md)

The next scientific action is to authorize staging this exact fixture for the bounded native writer run in the pinned isolated Isaac runtime. That receipt experiment has no robot-desktop dependency. If a full desktop boot is required first, the desktop scene closure and robot image approval remain prerequisites.
