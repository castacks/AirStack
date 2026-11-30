# R42 offline validation

Seven tests PASS in existing Docker Python, using a copied private `/tmp/rrm-r42-offline-review` tree, no ROS/SDK imports, no DSO loading and no complete entrypoint execution. Four exact-branch bash fixtures establish hold behavior and show why AUTOLAUNCH alone is insufficient. Three archive checks establish the exact R37 archive/all 16 checksummed members and reject truncated/modified input before use.

Raw commands, UTC bounds, monotonic duration and unittest output are in R42 evidence `offline-tests.*`. An initial test invocation could not find the unmounted repository directory in the robot container; it ran no test, preserved as `offline-tests-unmounted-root.*`. The successful invocation copied only test inputs into a new temporary tree. No production bind mount was changed. The tree contains no executable operational controller and is not selected by any ROS process.

Read-only verifier usage from a repository checkout:

```text
python3 -B RRM/engineering/F00-SIL-M02-R42/verify_archive.py RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz
```

Tests can be repeated from an isolated Docker copy preserving those repository-relative paths, with `python3 -B RRM/engineering/F00-SIL-M02-R42/test_offline.py`. No Docker daemon, ROS endpoint or OSMO credential is needed inside that fixture copy. The verifier never extracts or executes archive members.

These tests do not qualify OSMO launch, runtime isolation, physical-path exclusion, shutdown latency, original running-process restoration or a new target's ABI. Those remain explicitly blocked/live-only. Prior R37 native component qualification is reused unchanged rather than relabeled as R42 runtime qualification. No matched episode, latency distribution, truth/stationarity result or new F00 acceptance verdict was obtained.
