# T105 | Isaac Sim moving-camera trajectory

**Disposition A — GO.** One 12.0 s clean RGB/depth sequence, 121 paired
640 × 480 frames with camera pose, calibration and kinematic simulation
time, was recorded and verified.

- [Trajectory protocol](TRAJECTORY_PROTOCOL.md)
- [Archive manifest](TRAJECTORY_MANIFEST.json)
- [Calibration and scene geometry](calibration.json) · [Frame ledger](frames.jsonl)
- [Geometric verification](GEOMETRIC_OBSERVATION_VERIFICATION.md) · [Machine results](results.json)
- [Go/no-go decision](GO_NO_GO_DECISION.md)

The existing AirStack container supplied Isaac Sim
`5.1.0-rc.19+release.26219.9c81211b.gl` and an RTX PRO 5000 Blackwell.
A separate portable, headless Kit process reused the R1 stage/camera
scaffold and authored the fixed multidepth block scene. The live
AirStack process remained running. The archived USD scene records
static geometry and the final authored camera state; `frames.jsonl`
records the pose and timestamp for each observation.

To replay acquisition in the existing container, use a fresh output
and Kit portable-root directory. From the host checkout:

```sh
docker exec isaac-sim-livestream sh -c 'cd /isaac-sim && \
  timeout -k 15s 480s ./python.sh \
  AirStack/ore-ms/ore-ms-research/physics-sil/tide-t105/record.py \
  AirStack/ore-ms/ore-ms-research/static-isaac-capture-r1/input/stage.usda \
  /tmp/t105-replay --portable --portable-root /tmp/t105-replay-kit'
```

For verification only, extract the archived trajectory and use Python
with NumPy and OpenCV. From this directory:

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c SOURCE_SHA256SUMS.txt
python3 -B verify.py /path/to/extracted/trajectory /tmp/t105-verified.json
```

Check the downloaded archive digest against the manifest before extraction.
The verifier emits hashes for each observation file. New renders are
subject to renderer/runtime variation; original-byte verification uses
the archived data.
