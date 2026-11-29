# Offline qualification and reproduction

Verdict: **READY FOR CONTROLLED DEPLOYMENT**, on the pinned Linux x86_64 ROS 2 Jazzy / Fast DDS ABI only. This is an offline artifact verdict, not live qualification or permission to deploy during R37.

The archive contains the actual native guard plugin and shared client/server interposer. It excludes every stimulus/fault library and test executable. `IMPLEMENTATION.md` defines the observed/inferred event boundaries; `ACTIVATION_PROCEDURE.md` defines the later controlled session and restoration.

## Qualification results

| Check | Result | Evidence under `RRM/evidence/F00-SIL-M02-R37/` |
|---|---|---|
| Original/candidate native control comparison | 14 cases PASS; original deadline, predicates and latch preserved | `golden-native-differential.stdout.txt`, `static-source-audit.json`, `native-source-delta.json` |
| Actual DSO integrity, concurrency and causal fixtures | 34 assertions PASS | `integrity-fixtures/results.json`, `qualified-integrity-causal-tests.stdout.txt` |
| Exact original launch/environment plans | 9 checks PASS; mutating helper modes not run operationally | `final-helper-regressions.stderr.txt` |
| Actual native DSO and RCL/RMW traffic | 14 paired scenarios, all children exit 0 | `QUALIFIED_FIXTURES.json`, `qualified-fixtures/` |
| Relocated archive and original native executable bootstrap | PASS: both candidate DSOs actually mapped, 37 matched and complete attempts | `qualified-fixtures/relocated-native-executable/`, `relocated-real-native-offline.stdout.txt` |

The 57 assertions and 14 ROS scenarios overlap; they are not 71 independent requirement tests. The relocated bootstrap is an additional integration check. Healthy and installed-SDK ParameterService cases each cover the complete eight-second capture with 37 matched requests; short fault fixtures are explicitly sealed partial windows, not eight-second continuity evidence.

The actual installed `rclcpp::ParameterService` exercises the supported server callback implementation used by MAVROS. A separate synthetic service supplies deterministic missing/delayed/duplicate/reordered/invalid responses. The race shim pauses only the offline candidate after real pending-entry ownership. It demonstrates classification of that race; it does not establish that R34's historical timeouts had this cause. The sink fixture interposes the actual large-file `pwrite64` path, invalidates evidence, and leaves the actual candidate guard READY. Fault shims are excluded from the deployment archive.

No test uses domain 1, live MAVROS/PX4 services, flight commands or estimator truth. ROS tests use domain 197, localhost-only discovery and an explicit loopback UDP profile. The original executable bootstrap is a separate test child in that isolated domain; it does not restart the running original native process.

## Rebuild and exercise

Use the pinned SDK in a Docker container, a fresh `/tmp/rrm-r37-*` build directory and no other domain-197 experiment. The build helper copies source and writes only that temporary prefix; it never installs into the operational workspace.

```text
python3 -B RRM/engineering/F00-SIL-M02-R37/build_offline.py --container <SDK_CONTAINER> --build-root /tmp/rrm-r37-reproduction
```

Inside that container, source `/opt/ros/jazzy/setup.bash` and the existing workspace setup. Run the following sequentially, with `B=/tmp/rrm-r37-reproduction`:

```bash
"$B/build/rrm_differential"
for case in healthy native_parameter_server; do
  python3 -B "$B/source/run_isolated.py" --root "$B" --case "$case" --tag=-qualified --full-window
done
for case in delayed missing race wrong_type wrong_value set_failure sink_failure legacy reordered duplicate sim_clock periodic_timeout; do
  python3 -B "$B/source/run_isolated.py" --root "$B" --case "$case" --tag=-qualified
done
python3 -B "$B/source/test_integrity.py" --root "$B" --tag=-qualified --suite-suffix=-qualified
python3 -B "$B/source/test_component.py"
```

The supplied release journals retain the actual run prefixes: most use `-golden`, and race/sink use the final corrected fault-shim run `-golden-final`. Earlier development failures and their command/stdout/stderr logs are retained separately for transparency; they do not count as qualified runs. Final binary identity is checked in each qualified `run.json` and the package manifest. A source rebuild may produce different ELF bytes; repeat qualification before replacing the released artifacts.

## Bounds and interpretation

Native/server capacity is 1024/512 records over one common eight-second monotonic interval. Fixed journal sizes are 164096/82176 bytes; locked ring/commit memory is 172288/86272 bytes. One independent file-drain thread is added per process. No additional ROS executor, callback group or diagnostic publisher is added. Producers reserve a slot without waiting for a writer, file system or drain thread. No allocation, logging, mutex or retry loop occurs on the event-record path.

Source projection establishes unchanged control tokens, not zero observer effect or a hard real-time guarantee. Paired-fixture CPU time and maximum child RSS in `QUALIFIED_FIXTURES.json` include the whole synthetic fixture/guard processes; they are not measured incremental live overhead or an acceptance threshold. Actual resource use, mandatory deployment limits, shutdown latency and scheduling effects must be checked in the later authorized session.

Request identity uses canonical response-reader GUID, sequence, service, run and clock namespace, with the SDK layout/public-writer comparison explicitly pinned. Middleware source/receive clocks are unavailable. Server take timestamps include executor scheduling before take; they do not prove DDS arrival time. Timeout bounds and promise brackets preserve measurement uncertainty. Partial or missing phases remain explicit; absence of a server event does not establish server nonreceipt.

## Remaining live-only checks and decision

A single later PD decision must authorize the exact archive and only the reviewed MAVROS/native diagnostic startup and original-component restoration. Fresh lightweight preflight must establish simulation-only identity, no physical path or conflicting activity, current safe MAVROS/monitor state, effective supervision, exact loaded hashes and SDK/configuration match. Current latches must not be reset in place. There is no recorder, fault-injection or flight scope.

The live session must verify real MAVROS hook coverage, correlation, clock identity, bounded loss-free capture, practical CPU/RSS/filesystem behavior and exact restoration. If no timeout occurs, report non-reproduction and latency distributions. The historical cause remains unresolved until matched live evidence supports it. Original requirement verdicts remain 0 PASS / 0 FAIL / 28 incomplete / 1 exclusion.
