# R54 qualification scope

2026-11-30 UTC · baseline `8caa0d4dd` plus checksummed R54 working artifacts.

| Check | Result | Limit / evidence |
|---|---|---|
| Whole SDK/workspace payload hashes | PASS: 6,064,195,584 / 718,388,501 bytes, unchanged | `artifact-delivery-verification.json`; local bytes, not remote delivery |
| R37/R43 package identities | PASS; existing archives reused | Same evidence; prior R37 native qualification and R43 11-path image-layer ABI proof retained, no rebuild |
| Initial staging and prefix | PASS in focused suite | Existing 16-member R43 staging, no overwrite, exact R37 per-role startup/restored-environment planning; actual installed Jazzy filter only |
| Held target and outer entrypoint | PASS; new spec retains exact pinned base/credentials/resource fields and both false flags; two selected existing bash branch tests | `final-execution-path-tests.*`, `selected-startup-hold-tests.*`; no full entrypoint execution |
| Simulator hold correction | PASS; original frozen command sends startup under AUTOLAUNCH=false; new target overlay invokes only inert sleep | `simulator-hold-source.json`, final suite. Exact source command retained for audit; Compose escaping is not executed operationally. |
| New target-only teardown | PASS: 16 focused cases inside 20-test suite | Fake backend/clock/filesystem, exact command construction, three-second common budget, surviving/unreadable child-cgroup rejection, identity/protected/authority failures, timeout and no-retry behavior. No real backend termination. |
| Compose overlay merge | PASS: five assertions with installed Compose parser | `compose-merge-verification.json`; inert minimal base, no daemon/lifecycle/full rendered secret-bearing config |
| Evidence export | Supported SSH/SFTP mechanism and receiver SHA256 acknowledgment specified | Independent receiver, actual transfer, integrity acknowledgment and target filesystem persistence are live-only; not claimed exercised |

Final suite: **20 tests PASS** (four startup/delivery and 16 teardown); **two additional existing outer-hold tests PASS**. Earlier 19-test output is retained as an earlier successful run before adding the simulator-hold regression, not counted a second time. Compose's five assertions are configuration checks, not five original requirement tests.

Tests ran in a fresh private `/tmp` copy inside the existing Jazzy SDK container with `env -i`, bounded subprocesses and no credentials. They import ROS launch libraries solely to prepare argv; no ROS node/service/client is instantiated. All new helper backend mutations are replaced by fixtures; the actual Compose parser runs independently offline. New helper/source hashes and command provenance accompany the final run. Temporary diagnostic copies are removed after evidence preservation; no SUT process is stopped or restored.

Remaining live-only prerequisites are the explicit gates in `ADMISSION_GATES.csv`: legitimate ordinary access, actual new UUID/pod/owner, effective holds and no respawn, receipt/load/workspace manifests, actual ABI/mappings and no physical route, private GPU/storage/network/IPC/cgroup isolation, supervisor/monitor availability, measured target-specific teardown with inert sentinels, correct real hook/correlation/clock/loss coverage, scheduling/resource effect, independent export and final absence/disposal. Offline tests cannot guarantee a kernel/daemon/filesystem deadline or prove an operator-supplied binding. A failed live gate never becomes a waiver.
