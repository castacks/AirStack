# T75E | Integrated CUDA qualification

**BLOCKED** for scientific release · Workflow `airstack-dev-372` · 14 December 2026 UTC

## Integrated fixture

The native adapter, production guards and pinned T75A publication binding ran five native CUDA steps on the 256³ FP64 RK3/Strang configuration with ν = κ = 0.0024. The input was the sealed step-2 T75B engineering checkpoint, SHA-256 `475e37816ce22a1189820aad6b47bd73a1a158c83f13ed6f1b52e48c36e1d418`, with a fresh fixture clock. The fixture used the earlier engineering seeds and a short cadence. The guard override exists only in the fixture.

Three outputs were admitted at steps 1, 3 and 5, the native first crossings. An injected interruption after the second frame publication and before its journal receipt left an orphan frame and a partial file. The abort receipt selected the sealed step-1 checkpoint. Restore verified the ordered journal prefix and restored the native solver, CPU/CUDA/Torch, OU, NumPy and Python RNG states and the guard and publication cursors. Replay reproduced ten committed files and the terminal full solver state exactly. The integration test reused the T75B scalar-only/full-frame bitwise parity rather than running the legacy exporter again. [Fixture receipt](fixture.json) · [T75B baseline](../tide-t75b/README.md)

Independent CPU calculations used checkpoint Fourier weights to recompute velocity and scalar energy, dissipation, scalar production and divergence at steps 1 and 5. Maximum relative divergence was 4.7274e-16. Signed integrated balance errors were 0.4232% kinetic and 0.0490% scalar half-variance. CUDA peaked at 7.664 GB allocated and 7.875 GB reserved. The short history qualifies the integration and stop paths. T76 stationarity, A2/A4 and scientific results remain unmeasured.

## Provenance and production plan

The [execution seed index](execution-seeds.json) and [Box seed index](archive-seeds.json) agree on the T69, T71 and reused CPU/CUDA engineering seeds. None equals 761513, 762521 or 763531 in the available records. T69 scalar seed 7 is corroborated by the archived YAML and production manifest. The archive check includes the T71 manifest and the T75A tracked evidence used for the T75B baseline. Unindexed executions remain outside coverage.

| Source | SHA-256 |
|---|---|
| Frozen T75 protocol | `2d9908e49ca9c34aa548eb734d90f67d9a535ff1a6a960788afa26243424fd85` |
| Frozen solver design | `cac7a0c23d7685fb3a411bcafea989bb1ec68d205cd4f18aa90e67eb7d2a5d66` |
| T75A exporter | `3fa4f4d3b7049abfab551e21344f848f0798fdeee91bb08627c6caf6843ddaa6` |
| Publisher ZIP, all 569 members verified | `68b663f7f976ffe4f8d9ce7b5fcc4ee5e08ab07d8163f6dab553fe45069cda80` |
| Generated plan | `5dc57df07d50fa999a32982d073748377fd784c97786064354ebc18b673d991c` |

The [production plan](production-plan.json) enumerates 1,201 frame filenames and seven checkpoint target indices. Checkpoint filenames bind to the actual native crossing step. The clock rule is `t0 + 0.05*j*T_ref`. No T76 frames were generated.

## Archive immutability

A deliberate conflict test showed that the standalone Box `rclone copyto --immutable` invocation replaced one disposable probe frame in this environment. The verified source was restored and the remote SHA-256 matched it again. The production helper now uses batch copy with `--ignore-existing` for payloads and seals, then independently verifies SHA-256. A fresh live test replayed an identical upload, rejected a conflicting local payload on read-back and confirmed that the original remote bytes remained intact. The production archive destination is reserved for one attempt and one writer. [Conflict test receipt](immutable-corrected.json)

## Transport and allocation

The Box probe uploaded and independently read back **1,208 objects and 8,547,368,299 bytes**. The bulk group used 24 full scalar files and seven full checkpoint copies, yielding 46.49 MB/s upload and 111.19 MB/s verified read-back including hashes and seals. The other 1,177 objects were 256 KiB samples to measure object scheduling without generating another history. An injected pre-upload timeout recovered on retry. The measured per-object overhead and a 600-second retry reserve give **4,218 seconds (70.3 minutes)** for a projected 100 GB round trip within the 7,200-second preservation budget. This is a projection from measured size and count components. [Archive receipt](archive.json) · [Box probe](https://app.box.com/folder/447247048161)

The workspace pod matched OSMO UUID `cceca84f4f1b49468db9916bef230210`. The RTX PRO 5000 Blackwell `GPU-17194e29-090d-757c-9af0-2b3687c5fee8` had 48,401 / 48,935 MiB free and no GPU consumers during seven observations over 60 seconds after fixture teardown. The previous pod API denial leaves scheduler UUID binding and continued exclusivity unverified. The PD can disposition that residual allocation risk. The existing launch gate still requires scheduler confirmation for the 15-hour launch window.

The private scratch test physically allocated 110,000,017,408 bytes and released them. Box reported 674,734,526,903 bytes free. Workflow 372 was RUNNING at 19:10:58 UTC with 21 h 19 min remaining and a deadline of 15 December 16:30:42 UTC. [GPU samples](gpu.txt) · [Cgroup and device snapshot](allocation.json)

## Cgroup memory disposition

The cgroup limit was **51.54 GB**. The initial integration peaked at 51.43 GB total charged, including 43.72 GB inactive file cache. Peak anonymous memory was 3.28 GB, and the maximum charge after subtracting inactive file cache was 7.72 GB. That run added 43 limit events, zero OOM events and about 0.040 seconds of full-pressure stalls. Subsequent runs tested checkpoint persistence of the native guard itself. Full-pressure PSI avg10 reached **39.27%** with concurrent archive I/O and **41.95%** in the no-archive repeat. The isolated repeat peaked at 41.29 GB charged, 3.34 GB anonymous and at most 8.00 GB after subtracting inactive file cache. It accumulated 8.24 seconds of full-pressure stalls in 30.83 seconds, with zero OOM or limit events. File cache can be reclaimable and must be considered separately from anonymous and kernel memory. No kernel pressure cause is established by these counters. [Memory samples summary](memory.json) · [Isolated fixture](isolated-fixture.json)

The absence of OOM does not clear the sustained-pressure gate. Archive I/O is serialized around compute in the production command, and the live guard refuses or stops above 1% cgroup full-pressure PSI avg10. Production entry requires a bounded repeat on a workflow and storage path that satisfy the live guard throughout the test, plus scheduler exclusivity.

## Guarded entry

From `physics-sil` run the preflight by omitting `--execute`. Production mode first requires an unexpired Program Director one-attempt release, a matching independently supplied digest, and the pinned evidence and wrapper source roster. It checks workflow-to-pod identity, the device UUID, GPU occupancy, lifetime, cgroup memory conditions, scratch reservation, Box free space, a dedicated unused archive destination and the measured transport budget. It preserves the initial state hashes before stepping, stops on a guard failure and retains the last sealed prefix. The production command has no continuation flag. Checkpoint restore was qualified only in the bounded fixture, consistent with the frozen one-attempt rule.

```bash
python3 tide-t75e/launch.py --plan
python3 tide-t75e/launch.py --release "$T76_PD_RELEASE" \
  --release-sha256 "$T76_PD_RELEASE_SHA256" --source "$T76_PINNED_SOURCE" \
  --attempt "$T76_PRIVATE_ATTEMPT" --osmo "$T76_OSMO_CLI" --execute
```

The release schema is `T76-PD-release-v1` with decision `AUTHORIZE_T76_ONE_ATTEMPT`. It binds workflow, UUID, device, expiry, archive destination, the execution and archive seed indexes, and the six gate receipts specified in [launch.py](launch.py). The entrypoint requires valid release evidence and scheduler attribution, then rejects an unexpected GPU process, sustained memory pressure or insufficient lifetime. No release was issued during T75E.

## Reproduce the bounded tests

Use the [hash-locked CUDA dependencies](../tide-gpu-qualification/requirements-cuda.txt), verified publisher directory, and T75B step-2 checkpoint pinned above. Set `CUDA_VISIBLE_DEVICES` to the assigned device, `CUBLAS_WORKSPACE_CONFIG=:4096:8`, `OMP_NUM_THREADS=4`, `MKL_NUM_THREADS=4` and `OPENBLAS_NUM_THREADS=1`. Run the bounded fixture from `physics-sil` with `PYTHONPATH` pointing to the pinned dependencies.

```bash
export PYTHONDONTWRITEBYTECODE=1
timeout 300 python3 tide-t75e/memory_monitor.py "$WORK/memory.jsonl" \
  python3 tide-t75e/fixture.py "$T76_PINNED_SOURCE" "$T75B_CHECKPOINT" "$WORK/fixture"
python3 tide-t75e/memory_summary.py "$WORK/memory.jsonl"
(cd tide-t75d && python3 -m unittest -v test_guards test_publication)
(cd tide-t75e && python3 -m unittest -v test_launch)
```
