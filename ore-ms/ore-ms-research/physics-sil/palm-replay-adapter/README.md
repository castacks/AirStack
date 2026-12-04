# M11-SIL-T37 PALM field-replay adapter and offline qualification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 · predecessor `ddee81f90` · branch `ore-ms-orb-development`.

**READY FOR SEPARATELY AUTHORIZED HEADLESS TEST.** The minimal adapter reproduced all three T36 revisions through composed OpenUSD and a separate subprocess consumer. The verifier rejected all five field faults and the consumer received an operating-system denial on a premature fixture access attempt. The GPU-enabled live configuration was created and inspected in Docker's stopped state and removed. The adapter still needs its first observation of the active Isaac stage after a real Kit update. [T36 contract and fixture](../palm-replay-readiness/README.md) · [Offline verdict](offline-results.json)

## Implementation and independence

| Component | Evidence path |
|---|---|
| Writer and feeder | Decode the unchanged T36 manifest, with parent indices 1, 5 and 9 and all four native fields. Release A, B and C in order, withholding each next frame from the writer until the preceding acknowledgement. Author one anonymous sublayer per attempt in the scratch stage's session layer. Use exact USD ordinal keys 0, 1 and 2, binary32 values, binary64 per-field and frame times, explicit binary64 native positions, native indices/units, and source range identity and SHA-256. [Fixture](../palm-replay-readiness/fixture.json) · [Writer](writer.py) |
| Stage observer | Receives an active stage handle after the update bracket. Reads the composed layer and prims, enforces an exact authored key and one effective property source on every required attribute, and computes world positions with a fresh transform cache. Obtains values from the stage API without fixture data or writer buffers. The observer and writer run in Kit's main process. [Observer](observer.py) |
| Admission verifier | Outside the writer function, checks the observed revision, source and effective layer against the pinned reference before piping bytes to the consumer. Enforces the matrix and coordinate tolerances of T36, the timestamp and value bit patterns and the four field hashes. A separate host auditor reconstructs the expected coordinates and word hashes directly from the manifest and checks the clock and receipt chain. [Verifier](verifier.py) · [Host auditor](audit.py) |
| Consumer | One test-only program invoked in a fresh process for each approved packet. The issue handler parses and records the exact bytes, values and hash from stdin and uses a monotonic timestamp and epoch identifier. The sender checks the independent response. Landlock denies filesystem read/write after code and libraries load, and the child inherits only pipes. At A it attempts to open the real mounted reference file, which contains future values. Permission denial is required before issue acknowledgement. Docker networking is disabled in the run. C has an intake receipt and no successor issue. [Consumer](consumer.py) · [Release and receipt orchestration](run.py) |

The fixture preserves the original scalar header units and the separate u/v/w staggered axes. The static stage is metre-scale and Z-up, with an identity transform from PALM coordinates. No filtering or field interpolation is permitted. A held fallback for an absent time key must fail. Clock ordering binds release, attachment, post-update observation, consumer arrival and issue seal. PALM binary64 timestamps remain the environmental clock. [T36 semantics](../palm-replay-readiness/README.md#measured-offline-fixture) · [Stage](stage.usda)

## Offline evidence

Two disposable **CPU-only** validation containers ran the packaged OpenUSD 24.05 and CPython directly. The sandbox, read-only input, separate output, no network, dropped capabilities and unprivileged UID/GID match the live launch profile. The offline process used mock update ticks and never imported or started Kit. Both runs produced the same deterministic summary and three identical consumer payload hashes. Each had eight brackets, three consumer intake receipts, two sealed issues and 72 exact node words in both the composed stage and consumer data. [Offline summary](offline-results.json)

| Control | Observed result |
|---|---|
| Stale A at B gate | Rejected on revision order |
| A scalar under B marker | Rejected on payload identity |
| Swapped u/v payloads | Rejected on payload identity |
| v positioned on scalar y grid | Rejected on spatial coordinates |
| Missing w | Rejected on field roster |
| Premature target access while A was issued | Consumer received an OS permission denial. Both next-frame releases followed the preceding issue acknowledgement. |

Eight regression tests used packaged OpenUSD on the host. They covered the five faults, the real subprocess receipt and its sandbox, tampered packet bytes and release order, missing exact keys with held values, stronger composition overrides, wrong layer/type/provenance, transforms, timestamp/units and malformed update witnesses. The offline test includes the observed negative controls and catches acceptance before the independent acknowledgement. [Regression suite](test_replay.py)

The source, T36 fixture, stage, tests, launcher and auditor are pinned in `INPUT_SHA256SUMS.txt` (SHA-256 `07e6ac2738c236826e1ee9e2ce7f0241a4bc31707cec5aabc430d33e64074bcc`). The summary SHA-256 is `19cc0876f295bbc624b421e8439d8d498e32681c49a6ebf994c84ebdbaf6f0ca`. Raw offline traces include PIDs, timestamps and temporary layer identifiers, so they are retained outside Git at `/root/ore-ms-artifacts/t37/final-{a,b}/output/trace.json`. Their SHA-256s are `a71e5d56bdfab0896e5161d76168dec0726f3f1d6b84a0d66f8fee7b544f3aca` and `8a16f641840a884d0c04dfe4e1483ea89a0b511b1c98cd76a4e8d3bc1f345288` respectively. Both operational service snapshots matched before and after. [Input seal](INPUT_SHA256SUMS.txt)

Run the following from this directory with the pinned image cached locally. The scratch path must be fresh.

```sh
./live.sh --offline-container t37-offline-review /tmp/t37-offline-review
cmp offline-results.json /tmp/t37-offline-review/summary.json
```

For the eight regression tests on this host, use the packaged CPython and OpenUSD directly from the existing service's filesystem. This command creates no process in that service and loads no Kit application.

```sh
pid=$(docker inspect --format '{{.State.Pid}}' isaac-sim-livestream)
isaac_tree=/proc/$pid/root/isaac-sim
usd_lib="$isaac_tree/extscache/omni.usd.libs-1.0.1+69cbf6ad.lx64.r.cp311"
env PYTHONHOME="$isaac_tree/kit/python" PYTHONPATH="$usd_lib" \
  LD_LIBRARY_PATH="$usd_lib/bin:$isaac_tree/kit:$isaac_tree/kit/python/lib" \
  "$isaac_tree/kit/python/bin/python3" -B test_replay.py -v
```

## Sealed headless run and rollback

The launcher requires cached amd64 image `airlab-docker.andrew.cmu.edu/airstack/airstack@sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697` and image ID `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. Use one allocated NVIDIA GPU selected by UUID on the qualified 5.1 driver path. Stopped preflight verified the RTX PRO 5000 Blackwell reservation on driver 580.126.20. GPU scheduling and live Kit capacity remain runtime prerequisites. The launcher checks exact binds and GPU reservation, uses private IPC and a read-only root, and verifies input hashes both inside the worker and after exit. The only host mounts are the sealed staged inputs and the fresh results directory. [Launcher and pin checks](live.sh)

The stopped preflight never starts a worker. Run the second command only with separate Director authorization and the scheduler-approved GPU UUID. Use distinct fresh scratch paths.

```sh
./live.sh --live-preflight t37-config-review "$ORE_T37_GPU_UUID" /tmp/t37-config-review
./live.sh --live "$ORE_T37_APPROVAL" t37-headless-01 "$ORE_T37_GPU_UUID" /tmp/t37-headless-01
```

The authorized run uses one headless startup and eight post-startup brackets, with one app update per bracket. No robot, camera, ROS clock or external asset service is needed. The host allows 295 seconds attached with a five-second kill grace. A missing post-update callback, incorrect update number, stale or mismatched snapshot, bad receipt or missing fault rejection stops the run. The worker logs accepted and rejected brackets, writes and fsyncs the trace before Kit shutdown, and emits its SHA-256. The host requires the matching marker, clean exit, unchanged input hashes and a passing independent audit. [Runtime runner](run.py) · [Independent audit](audit.py)

On success, timeout, interrupt or failure the launcher removes only its labeled scratch worker and compares the operational snapshots. It retains logs, trace (when written), state and input verification in scratch. If the launcher itself is killed before cleanup, inspect the exact container ID recorded in `container-id.txt`, confirm its label `ore-ms.task=M11-SIL-T37` and expected run name, and remove that ID with `docker rm -f`. Compare the saved operational snapshot with the current services. Existing operational services are outside rollback. A second Kit run requires a separate decision.

Live qualification still needs to show the active Kit context resolves the sealed stage and revision after each witnessed update, that the real Kit callback and counter form the required bracket, that the consumer receives the exact packet from that live readback, and that the sandboxed worker shuts down durably. T37 supplies no live Kit field receipts or scientific scores. Preserve T34's **HOLD**, T35's forecast-route closure, and all M11 dispositions. [T34](../d12-width-forecast/README.md) · [T35](../d12-temporal-information/README.md) · [Director reconciliation](../../18_RESEARCH_ROADMAP.md#acceptance-reconciliation)

## Exact traceability

T37 inherits T36's WP05/V02,V07 mapping (M06-R01/R02 → INT-09 through INT-12 and PHY-22) and WP06/V02,V08,V10 mapping (M07-R03/R05 → INT-13, M08-R02/R07 → MATH-21 and INT-14/INT-15). The exact dependencies and IS02–IS08 interface boundaries remain as recorded there. INT-17 ← INT-16, ML-23 remains **OPEN/HOLD**. M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE** and R4 cadence **FAIL** retain their existing scope. No M05–M10 production changes or M04/M12/M13 work. [T36 exact WBS crosswalk](../palm-replay-readiness/README.md#offline-check-and-exact-traceability)
