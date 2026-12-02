# M11-SIL-T03 static Isaac RGB radiometry engineering qualification

2 December 2026 UTC. **BLOCKED before acquisition.** The pinned Isaac runtime started in an isolated Kit session and resolved the three required annotators. Preflight did not establish a qualified linear ceiling for native `HdrColor` or an independent observation of the effective renderer state and reset tied to a completed native render. Acquisition stopped at **0 of 16 engineering frames**. Native radiometry remains unqualified for the frozen static contract. [T02 protocol](README.md) · [Frozen validator](validate.py) · [T01 evidence contract](../CONTRACT.md)

## Exact traceability

ORE-MS-EXP-PER-001, Phase IV, M11 Independent Simulator Verification. T03 began on `ore-ms-orb-development` at T02 commit `95ba5db4c701cdb71731bd2c188345bd331b0e8e`. Authorization covered static engineering acquisition.

| Scope | Requirements and verified T02 links |
|---|---|
| WP01, V02/V03 | M01 R02/R03 and M02-R01–R04. The selected homogeneous visible term is M02-R01/R02. M02-R01 links `MATH-06 ← MATH-02, PHY-09` and `PHY-09 ← PHY-02`. M02-R02 links `PHY-13 ← PHY-09`, `PHY-14 ← PHY-13` and `PHY-23 ← PHY-14`. |
| WP03, V02/V05 | M04-R01–R05 and M06-R01. The M06-R01 links are `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The engineering checks cover surveyed center-ray depth, first-hit identity and static frame association. |
| Held live acceptance, V11/V12 | `INT-17 ← INT-16, ML-23`. This is the existing live-acceptance dependency. |

[M11 traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [M02 traceability](../../m02/REQUIREMENTS_TRACEABILITY.csv) · [M04 traceability](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [M06 traceability](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

## Runtime, isolation and return to service

- The available image matched the historical Linux/amd64 pin, manifest `sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697`, config `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. The packaged build was Isaac `5.1.0-rc.19+release.26219.9c81211b.gl`, Replicator `1.12.27+107.3.3`, Synthetic Data `0.6.13+69cbf6ad`, and Hydra RTX `1.0.0+69cbf6ad`. The probes selected the visible RTX PRO 5000 Blackwell by GPU UUID. The operational simulator also used that GPU.
- The test containers used a separate network namespace, private IPC, a read-only root, UID/GID 1234, zero effective capabilities and `NoNewPrivs=1`. They published no ports and mounted no operational files or Docker socket. The first isolation check rejected the presence of `tunl0`. A recheck measured that interface down, found no non-loopback routes, and found no serial, USB, input, SPI or I2C devices. Both Kit probes reported ROS bridge and Pegasus disabled. The isolated containers were removed after the probes.
- The first Kit startup logged a shader cache write error and an RTX scene renderer initialization failure. Redirecting Kit's portable root to private writable scratch removed those messages in the retained retry. The retry resolved `HdrColor`, `distance_to_image_plane`, `instance_id_segmentation` and `ReferenceTime`, and the native time resolver was callable. Installed declarations identify `HdrColor` as a four-channel float16 output and expose a native reset command. These checks established the available interfaces. [NVIDIA Kit portable root](https://docs.omniverse.nvidia.com/kit/docs/kit-manual/107.0.3/guide/configuring.html#portable-mode)
- The operational AirStack scene was never switched, so no restoration action was required. Passive before/after snapshots matched for the AirStack containers, start times, restart counts and Isaac/PX4 process IDs. No actuation commands were issued. The check establishes service continuity at the container and process level. End-to-end operational readiness was not exercised.

## Acquisition and uncertainty

The available half-float declaration establishes the encoded type. It supplies no linear ceiling or clipping headroom for the installed RTX signal path. The available reset command and reference resolver likewise supply no witnessed reset or effective settings for a particular rendered packet. T03 stopped at the provenance gate before opening the engineering fixture or attaching a render product. The 5 m and 10 m arms each retain all eight predeclared slots as unacquired in the blocked run manifest. There are no native raw buffers, per-frame witness rows or scientific frames. [NVIDIA HdrColor interface](https://docs.omniverse.nvidia.com/kit/docs/omni_replicator/1.13.30/source/extensions/omni.replicator.core/docs/API.html#hdrcolor) · [NVIDIA reset interface](https://docs.omniverse.nvidia.com/kit/docs/omni.usd/1.13.10/api/classomni_1_1usd_1_1UsdContext.html)

Dark-subtracted transmission, source doubling, blocked-source leakage, repeat drift and half-float uncertainty were unmeasured. There is no observed floor or full bound to compare with the frozen `0.005 T` budget. The unchanged validator returned **BLOCKED**, exit 2, on the empty engineering directory because no native `manifest.json` existed. The focused validator suite passed eight tests and skipped the retained R4 receipt check because its artifact directory was unavailable. The validator run and the suite did not evaluate native T03 measurements.

## Evidence and decision

Local evidence is under `/root/ore-ms-artifacts/m11-sil-t03.4wNGCHOp`. It includes the blocked run manifest `preflight-run.json`, exact frame roster, raw startup and isolation transcripts, runtime and package file identities, probe sources, validator output and passive operational snapshots. `SHA256SUMS.txt` verified and has SHA-256 `f985cb72381b32410b7ea6309e71a026098da823e6cc2f7cc40da29148824a3e`. The blocked run manifest records the absence of a native acquisition manifest.

**The separate 5 m → 10 m scientific experiment is not ready for authorization.** The engineering prerequisite is a qualified linear operating range and an independent, frame-bound effective-state and reset observation path. A completed T02 engineering bundle must then satisfy the frozen validator and support a witnessed uncertainty bound including transfer to the scientific preset. The existing M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL** and INT-17 **OPEN / HOLD** remain in force. [Director disposition](../../18_RESEARCH_ROADMAP.md)
