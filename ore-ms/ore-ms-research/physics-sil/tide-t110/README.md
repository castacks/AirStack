# T110 | Bounded independent simulator qualification

**Disposition B.** All 11 frozen M11-R1 science tables reproduced exactly.
The native WP03 fixture passed the scoped geometry comparison. T105 depth,
poses, calibration and kinematic times replayed, with RGB byte variance.
Direct native step evidence and retained ROS packets resolve the historical
cadence discrepancy. INT-17 fails the frozen exact-time requirement.

| Deliverable | Scope |
| --- | --- |
| [Qualification requirements](M11_QUALIFICATION_REQUIREMENTS.md) | Original criteria, observed values, and individual verdicts |
| [Independent simulator agreement](INDEPENDENT_SIMULATOR_AGREEMENT.md) | Native geometric reference comparison and physical limits |
| [Replay qualification](REPLAY_QUALIFICATION.md) | Original CPU tables and separate native capture replay |
| [Runtime and cadence](RUNTIME_AND_CADENCE_QUALIFICATION.md) | Platform, wall timing, current ROS startup and raw evidence |
| [INT-17 decision](INT17_DISPOSITION.md) | Root cause, explicit closure path and proposed wording |
| [M11 recommendation](M11_ACCEPTANCE_RECOMMENDATION.md) | Remaining qualifications and decision boundary |
| [Requirement receipt](requirements.csv) · [Numerical results](results.json) · [Manifest](evidence.json) | Machine-checkable review and archive pins |

Preserve [T104](../tide-t104/README.md), [T109](../tide-t109/README.md)
and the frozen procedures. T110 ran no OSMO submission or downstream
research. For offline verification, extract the archive under a scratch
directory beside the original `t105-isaac-20261219` evidence, and run
`python3 -B verify110.py /path/to/extracted` with the pinned T105 NumPy and
OpenCV environment. For CPU reproduction use [M11-R1 requirements](../../m11/REPRODUCTION.md),
execute frozen `m11/run.py` into fresh scratch, compare all 11 science
hashes and supply the regenerated decision CSV to the frozen tests.
The original package checksum for the later-extended traceability CSV
is checked against its original Git blob.

For a separately authorized equivalent live campaign, stage the immutable
inputs named in the archive and use [the existing-container launcher](run_live_existing.sh).
The initial [isolated launcher](live.sh) was blocked at GPU initialization.
T110 used a separate Kit process in the existing pinned container and
a localhost-only ROS domain. Container identity and start time of the
operational AirStack session were preserved.
