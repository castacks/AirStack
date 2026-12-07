# RRM-C001-F00 — M02-SIL-R104

**2026-12-07 UTC · BLOCKED — VERIFIED DEPENDENCY CLOSURE.** Predecessor R103 at `de6c92dda`. Candidate reserved as `RRM-C001-STAGEC-CANDIDATE-001` for Linux/amd64 ROS 2 Jazzy. The candidate has no build or runtime identity yet. [Candidate manifest](CANDIDATE_MANIFEST.json)

## Acquired inputs and remaining build gate

| Build input | Result |
|---|---|
| CUDA base | Verified the historical Linux/amd64 child manifest `sha256:605fb0c8acf8674e164d822da8a8521f3a655056e569f0899e72ae940e1fe7dc` and config `sha256:c04d5b77a27ff92cdd123bb52bf4b4a5fb4ce7a3d4279c1c5acca425967b2766` via registry metadata. The registry reports five layers. No layer pull was needed during prebuild verification. |
| Reviewed source and M04A | R69 patch passed `git apply --check`. All eight sealed M04A package files and wrapper passed the existing checksums. Source baseline for the replacement remains the reviewed R70 build revision and gitlinks, with the separately reviewed locked recipe. |
| Stereo, TPM, DDS | Downloaded the exact stereo archive and matched the recipe hash. Archived the TPM commit recorded by R70. Resolved all six DDS Router 3.4.0 import refs to commits, fetched each, and staged a source archive including the five exact Fast-DDS gitlinks. The foonathan vendor's nested `foonathan/memory` v0.7-3 commit was also resolved and archived. The current vendor CMake file still attempts a Git download. Its offline consumer must use the already staged source through a reviewed build-only change. |
| Foxglove | Downloaded the versioned vendor Debian package and verified package `foxglove-studio`, version `3.7.0`, architecture `amd64`. Recorded its SHA-256 and exact direct dependency list. Those dependencies belong in the signed apt closure. [Vendor release](https://docs.foxglove.dev/changelog/foxglove/v3.7.0) |
| Ubuntu/Jazzy package closure | **Missing.** Both build and runtime stages need a verified signed Noble/Jazzy apt pool, including `apt-keyring.gpg`, `apt/dists/noble/InRelease`, matching indexes and all selected amd64/all .debs. The historical inventory includes `ros-jazzy-mavros 2.16.0-1noble.20261105.153218`, `ros-jazzy-mavros-msgs 2.16.0-1noble.20261105.061508`, `ros-jazzy-rclpy 7.1.13-1noble.20261105.084753`, and `ros-jazzy-launch 3.4.13-1noble.20261025.200209`. Those are installed-version observations, not a usable signed source/index/deb resolution for the new candidate. |
| Python and GeographicLib | **Missing.** The locked path needs the complete hash-checked Python 3.12/Linux wheelhouse for both stages, and `geographiclib.tar.gz` containing the recorded EGM96 geoid/gravity and EMM2015 magnetic files. R70 records observed file hashes. Verified payload archives and wheel closure are unavailable in this attempt. |
| Complete bundle | **Missing.** No verified `dependencies.tar` and matching provenance/checksum exist with all the inputs above. The staged component files and their provenance are ready to reuse when the remaining members are resolved. |

[Acquisition receipts](../../evidence/F00-SIL-M02-R104/acquisition.txt) · [Component checksums](../../evidence/F00-SIL-M02-R104/ACQUIRED_SHA256SUMS) · [Resolved DDS sources](../../evidence/F00-SIL-M02-R104/dds-inputs.txt) · [Checks and build disposition](../../evidence/F00-SIL-M02-R104/validation.txt) · [R69 full dependency inventory](../../handoffs/F00_SIL_M02_R69_HANDOFF.md)

## Build and R81 disposition

The build was withheld before the first image or package command. No build exit code, native/link qualification, image digest, installed archive, package version inventory, or successful R81 compatibility exists for this candidate. The current 24-hour workspace allocation was also near expiry. Staged components are local to that workspace at the path in the acquisition receipt. Preserve them through the approved artifact path before expiration if they will be reused.

| Historical R70/R81 binding | Candidate disposition |
|---|---|
| R70 SDK image config | Await candidate-specific config ID and Linux/amd64 identity after the locked build. |
| `/root/AirStack/robot/ros_ws/install` and retained source/build/common targets | Preserve the same container mount layout. Bind a new verified tree after native build, ELF/plugin linkage, package-prefix and symlink closure checks. |
| `/rrm-m04a/install/interface_bringup` and sealed wrapper | Use the verified sources and wrapper. Await a newly installed overlay with matching helper/launch bytes and a new tree fingerprint. |
| R81 selector and review/episode inputs | Preserve the historical files and Stage D inhibit. Generate the candidate-specific selector and review fingerprint only after actual artifact identities, packages, mounts and file hashes are available. No candidate render authorizes runtime. |

**Smallest corrective action.** Complete the missing signed apt closure, wheel lock and GeographicLib payload; wire the exact staged foonathan source into the offline DDS build; package and hash the complete bundle. Use an amd64 workspace with time to perform the locked SDK build, underlay and M04A build, offline checks, and artifact export. Check the existing required ROS types and package prefixes, ELF dependencies, symlinks and installed wrappers before creating a candidate-only R81 binding. Keep Stage C/D held with no physical devices and scoped containment. This is a replacement candidate. Its image and installs require new identities and a compatibility review. No frozen F00 record changed.
