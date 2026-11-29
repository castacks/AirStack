# R37 qualification result

**READY FOR CONTROLLED DEPLOYMENT — offline qualification only.** The actual isolated guard plugin and matched RCL/tracetools interposer exist, compile against the pinned ROS 2 Jazzy/Fast DDS SDK, dynamically load, and pass component exercises. No operational deployment occurred.

Starting branch/baseline: `ore_proj` / `01e663eded18b0ecfe7788c3ac463c41fc27d6c6`. All source and binaries are isolated from the original F00 installation. See `RRM/engineering/F00-SIL-M02-R37/OFFLINE_QUALIFICATION.md` and `ACTIVATION_PROCEDURE.md` for reproduction, proposed startup, stops and rollback.

## Delivered artifacts and provenance

| Artifact | SHA256 |
|---|---|
| `rrm-matched-r37-linux-x86_64.tar.gz` (1024611 bytes) | `151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5` |
| `librrm_matched.so` | `76eb3c783ed94ceb5eb1fc026b18ba19da290f2331ef9488bca68bda06670a41` |
| `libmavros_interface.so` | `0af97206fb0e03c4226835739dc44d9c17b1ad5ce186bc227dd9d141b23022d3` |
| Original native plugin, unchanged | `5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b` |

`ARCHIVE.json`, `PACKAGE_MANIFEST.json`, `PACKAGE_SHA256SUMS` and `DEPENDENCIES.json` pin the exact binary, source and SDK identities. The archive has both DSOs, pluginlib resources, checksums, integrity/correlation tool, original-process snapshot/plan/exec/stop helper, activation/rollback instructions and license notices. Fault fixtures and test executables are excluded. Full private environments are never evidence artifacts.

The final archive was extracted to a new temporary prefix; all checksums and SDK hashes passed, `ldd -r` found no unresolved symbol/dependency in either DSO, and the packaged validator accepted 37 matched/complete native attempts (36 Get, 1 original initializer Set). See `sealed-archive-verification.*`. A previous archive with identical DSOs also passed actual original-executable/pluginlib bootstrap in a separate loopback domain197 test child; both candidate mappings were witnessed, 37 attempts completed, and its two children exited0. The final archive changes tools/docs only; both ELF hashes are identical to every qualified case.

## Executed qualification

- **14 native differential cases PASS:** valid response, unavailable service, missing/timeout, ready boundary, type/value/nonfinite/count/null errors, transport exception, stale/freshness boundary, noninitialized and disabled diagnostics. Source-token projections exactly preserve original guard and installed Client control statements.
- **34 integrity/correlation assertions PASS:** actual fixed journal/drain, concurrent400record success, capacity overflow rejection, regression/truncation/corruption/incomplete/abrupt/interrupted write rejection, preexisting-file preservation, real matched lifecycle, wrong epoch/clock/GUID/duplicate-key rejection, and actual component fault traces. Latest packaged-parser source replay passes the same34 checks (`final-parser-integrity.*`).
- **9 launch-plan regressions PASS:** original argv/unrelated environment preserved, exact restored environment, role/domain/path/prefix/preload checks. Mutating helper exec/stop modes were not run against operational processes.
- **14 paired ROS scenarios:** healthy, installed SDK ParameterService, delayed, missing, pending-owner race, wrong type/value, startup Set failure, sink failure, legacy take, reordered/duplicate replies, simulated ROS clock and periodic timeout. Each uses the exact two production library hashes above and exits0. The installed SDK server and healthy cases each include the complete8swindow/37matches; other cases explicitly use partial windows.
- **Relocated original-executable bootstrap PASS:** additional integration proof described above. This is not an operational restart or runtime qualification.

The57 assertions overlap the14 scenarios and are not57 original requirement verdicts. Synthetic delayed/race fixtures demonstrate discriminating evidence, not the historical R34 cause. Sink failure was injected on the actual `pwrite64` path: evidence rejected while original guard READY behavior remained intact. Periodic timeout produces READBACK_UNVERIFIED, clears verification, and accepts a later genuine valid Get without retrying initialization or changing any parameter.

## Timing and identity findings

Supported correlation requires the pinned Fast DDS CustomClientInfo layout. Public client GID is the request-writer GUID; the server's request header uses response-reader GUID. Writer identity is verified against the public getter; canonical reader GUID plus sequence/service/run/clock epoch is matched by actual RMW traffic. No nearest-time, entity-ID arithmetic or sequence-only association is used. Response header GUID/source/received timestamps are not treated as valid where the backend does not initialize/support them.

All causal timing is host CLOCK_MONOTONIC. Header wall clock has a bracket, not an absolute UTC accuracy guarantee. Original250msdeadline,500msfreshness/safe receipt conditions,100msadmission lock,200mswall timer, typed1.0initializer and startup latch are unchanged. Promise completion and wait deadlines are bracketed, and missing phases remain incomplete. Raw DDS arrival versus pre-take executor queueing remains inseparable with these supported hooks.

`full-window-latencies.json` records measured offline distributions. For the installed SDK ParameterService case, observed wait median/max is0.424311/2.984703ms, server callback0.009334/0.110838ms, and post-take-to-promise0.016925/0.043646ms. These characterize the synthetic offline workload, not live MAVROS latency or accepted performance thresholds. CPU/max-child-RSS in `QUALIFIED_FIXTURES.json` includes both test processes and is not incremental instrumentation overhead.

## Bounds, safety and operational status

The journal is fixed1024native/512server records over8s; files164096/82176bytes, locked ring/commit memory172288/86272bytes, one independent drain thread per process. Event producers have no allocation, blocking file operation, mutex or spin retry. No diagnostic ROS publisher, timer, executor or control/actuation client is introduced. Failure/loss/unsealed data cannot be accepted as a valid full capture. Source equivalence is not a zero-observer-effect or hard-real-time claim.

Original native host105537/start156283256 and MAVROS72464/start154999163 remained the same domain1 processes, without the candidate DSO mapped; original plugin hash is unchanged (`operational-integrity.json`). No domain1 ROS calls, operational writes, startup/restart/reset, truth activation, flight, physical actuation or push occurred. Current readiness was intentionally not resampled; R35's STARTUP_NOT_VERIFIED remains historical, not a fresh observation. No operational rollback is needed because operational files/processes were unchanged. All offline child processes were reaped.

## Next executable decision

Authorize **one simulation-only matched diagnostic session using this exact archive**, limited to the reviewed MAVROS/native startup and original-component restoration. Apply the reusable lightweight preflight and pinned SDK/guard checks. Do not reset the existing latch in place, repair parameters, change deadlines, activate truth or issue flight/fault commands. Fresh safe-state observation, effective launch supervision, actual loaded mappings, full loss-free live hook coverage/correlation, mandatory resource limits and practical restoration are live prerequisites/checks. No automatic retry after a critical stop.

The historical timeout mechanism remains unresolved until that capture. A non-reproducing trial must report observed latency/ages without attributing historical causality. Requirement status remains **0 PASS / 0 FAIL / 28 INCOMPLETE/BLOCKED / 1 EXCLUDED**; all29original mapping/criterion/history columns are byte-value preserved in the appended R37 disposition. M01-SF01 is unchanged. The unrelated roadmap edit remains byte-identical and unstaged.
