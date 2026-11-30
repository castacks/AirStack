# R43 qualification scope and results

**33 deterministic tests PASS** in the existing robot Docker environment with copied private `/tmp` test inputs. Runtime ROS nodes/services/DSOs were not started or loaded. `ros2launch`/`launch` modules were used only to prepare command arguments. The first26 tests passed; seven additional restoration/configuration/target-refusal/parameter/whiteout checks were added; final33 all passed. Raw outputs and UTC/monotonic command provenance are in R43 evidence. The original SDK image-export CLI timed out; later independent retained-output verification is reported separately and does not erase that failure. The verified archive is now available locally, with complete blob/layer/SDK integrity proof, but has not been uploaded or loaded.

| Axis | Actual exercise | Limit |
|---|---|---|
| Image identity | Current local image config/layers compared to immutable registry config metadata; versioned tag query; Compose exact-ID/no-pull parser; current11 SDK path hashes | Complete image locally verified; no future target delivery/access. Jazzy metadata is not proof of native ABI. |
| R37 staging | All16 actual member hashes, modified/truncated input rejection, no overwrite, interrupted-copy cleanup | Temporary offline prefix only, no runtime activation. |
| Startup hold | Proposed real-base YAML has both explicit false flags; retained exact R42 baked-branch evidence/hash | No new held instance exists. Entire entrypoint never executed. |
| Initial startup selection | Actual installed Jazzy executable-prefix filter; exact R37 per-role argv/env plan; expiration/other-executable/unreleased/protected/wrong-target rejection | Operational exec and full launch ordering remain live-only. |
| Restoration integrity | All22 actual baseline file hashes; native plugin original distinct from diagnostic; original bytes preserved beside an overlay; fixture corruption detected and original bytes restored; exact original environment plan | File/environment restoration is not process restoration or a complete workspace closure. |
| Lifecycle/failure | Synthetic trace sequencing, common clock, strict3s boundary, missing absence, wrong target/container, rejected R38 graceful mechanism, corruption/mapping, critical-stop latch/no retry | No Docker kill/cgroup/backend timing exercised. Validator cannot establish truth of supplied flags or replace the real supervisor. |

All originals and R37 native control-predicate projection remain unchanged. No acceptance criterion,250msdeadline,500msfreshness or3sstop allowance was relaxed. Added bounds are diagnostic/offline transfer guards, not original F00 performance PASS thresholds. All original F00 verdicts remain unchanged.

Reproduction from a private Docker copy preserving repository-relative paths:

```text
env -i PATH=/usr/bin:/bin PYTHONPATH=/opt/ros/jazzy/lib/python3.12/site-packages python3 -B RRM/engineering/F00-SIL-M02-R43/test_qualification.py
```

Inputs: unchanged R37 archive, actual22-file restoration archive and proposed R43 files. No Docker socket, OSMO credentials or active ROS graph is needed by the tests. Private fixture directories clean up automatically. The separate copied test-input tree is inert diagnostic material, never on a selected launch/plugin path.

Remaining live prerequisites: real allocation/owner/key/input binding; verified image and frozen workspace/ABI; private daemon/namespaces/mounts/GPU/FCU; watchdog outside the components with target-specific kill/absence authority; actual startup timing/mapping, one8strace, resource characterization; measured≤3starget termination; original-mode startup/hash/state evidence; durable export and final target/backend disposal. Until the payloads are published with target access and the release prerequisites are bound, outcome is **BLOCKED — EXTERNAL ACTION REQUIRED**.
