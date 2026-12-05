# RRM-C001-F00 — M02-SIL-R69

**2026-12-05 UTC · BLOCKED — AUTHORITATIVE INPUT**

Predecessor RRM-C001-F00 — M02-SIL-R68 at `574f8ae8de63de3abfda5806c0e67da00506e9c2`, verified on a clean `ore_proj`. The proposed locked recipe is ready for review. It has no authoritative dependency bundle to consume. [R68 verified inputs](../evidence/F00-SIL-M02-R68/build-input-manifest.md)

## Dependency inventory

| Input and original consumer | Required authority and verification |
|---|---|
| NVIDIA CUDA Noble base, both Dockerfile stages | R68 verified the Linux/amd64 child manifest `sha256:605fb0c8acf8674e164d822da8a8521f3a655056e569f0899e72ae940e1fe7dc`. The override uses it directly. |
| Ubuntu Noble and ROS Jazzy apt, both stages | The original recipe uses moving Ubuntu and ROS sources and a rosdistro master key. Ubuntu and ROS publish snapshot services. No approved snapshot pair, signed package closure or verified transitive package set is recorded for this build. Resolve both stages' direct requests and transitive amd64/all packages against approved dated sources. Capture upstream signed Release/index and deb hashes, and supply a signed flat selection of the resolved versions in a local repository with layout `apt/dists/noble/InRelease`, component `main`, and `apt-keyring.gpg`. Verify the signing key through the artifact authority and retain upstream provenance. [Canonical snapshots](https://snapshot.ubuntu.com/) · [ROS snapshots](https://snapshots.ros.org/) |
| Python packages, builder and runtime pip | The existing explicit pins and ranges remain. Resolve direct requirements and transitives to an approved Python 3.12/Linux wheel set under `wheels/`, with one selected compatible version per distribution and recorded wheel hashes. Pip selects only from that verified bundle. No complete lock is recorded. |
| DDS Router, builder | The original imports the `v3.4.0/ddsrouter.repos` file and downstream sources. Supply `dds-router.tar.gz` with the imported repository directories as archive roots, plus the upstream repos-file hash and full resolved commits. The existing colcon invocation consumes that tree. The release ref is published and the complete resolved export is unavailable here. |
| TPM, builder | The original clones the default branch. Supply `tpm.tar.gz` with the selected upstream commit's tree at archive root, proven by commit and archive hash. No approved commit is recorded. |
| MAVROS GeographicLib data, both stages | The original MAVROS installer downloads datasets. Supply `geographiclib.tar.gz` rooted at `GeographicLib/` with approved dataset identifiers and hashes, including the EGM96 grid. No complete verified export is recorded. |
| Foxglove desktop, amd64 runtime | The original fetches a latest deb. Supply `foxglove.deb` tied to an approved release with exact version, architecture and SHA-256. Include its transitive dependencies in the signed apt selection. No approved deb identity is recorded. |
| Stereo image_proc, builder | The checked-in recipe pins image_pipeline `6c3df3099bc7b1ec92215719215c8eefd0d3aa69` and archive SHA-256 `313d097f361918c0e0c7a547c95b83b8a8deba8cb1a3b4f5909ed55a3a9d2582`. Supply that archive as `stereo.tar.gz`. The existing checksum and in-tree correction still run. The identity is known, and R69 did not fetch its bytes. |

## Proposed lock and validation

The [Dockerfile patch](../engineering/F00-SIL-M02-R69/Dockerfile.robot.patch) and [Compose override](../engineering/F00-SIL-M02-R69/build.compose.yaml) are opt-in. The default service still uses its original Dockerfile. A common input stage verifies the SHA-256 of `dependencies.tar` before extracting it and checks for the required files. Both stages inherit its signed local apt source and offline wheel directory. The patched consumers replace direct downloads with fixed paths inside the bundle. Compose selects network `none` for build steps and drops inherited cache sources.

The artifact custodian must provide the approved archive SHA-256 separately from the archive and a reviewed `provenance.json` inside it with source references, signer identities, versions, commits and package/artifact hashes. Verify the provenance, package closure, archive layout and signatures before authorizing execution. The recipe checks the outer archive and required entries. It does not validate the provenance document's semantics, calculate a package closure or authenticate the custodian.

`git apply --check` passed. Temporary-copy review confirmed both stages inherited the input stage and redirected the apt, pip and external download paths. The extracted shell gate returned 0 for a synthetic archive and 1 each for a wrong SHA, an archive missing a required member, and an absent archive. Compose rendering confirmed the alternate Dockerfile, pinned base, named input directory, digest argument and disabled build network/cache sources. Compose rejected an unset digest. These checks exercised argument flow and the shell gate. They did not exercise BuildKit, apt signature/closure resolution or a real artifact bundle. An initial local validation attempted to use the unavailable `patch` utility. Validation was completed using `git apply` in a temporary repository.

## Conditional build invocation

After approval and delivery of the verified bundle, use a separate clean checkout containing R69. Generate the proposed Dockerfile in a temporary tree, leaving the tracked Dockerfile intact. The directory passed as `RRM_DEPENDENCY_DIR` must be absolute and contain the verified `dependencies.tar`.

```bash
rrm_r69_pkg=RRM/engineering/F00-SIL-M02-R69
rrm_r69_root="$(pwd)"
rrm_r69_tmp="$(mktemp -d)"
mkdir -p "$rrm_r69_tmp/robot/docker"
cp robot/docker/Dockerfile.robot "$rrm_r69_tmp/robot/docker/"
git -C "$rrm_r69_tmp" init -q
git -C "$rrm_r69_tmp" apply "$rrm_r69_root/$rrm_r69_pkg/Dockerfile.robot.patch"
install -m 0644 "$rrm_r69_tmp/robot/docker/Dockerfile.robot" robot/docker/Dockerfile.robot.locked

env -u AIRSTACK_REGISTRY_CACHE -u AIRSTACK_REGISTRY_CACHE_PUSH \
  RRM_DEPENDENCY_DIR="${RRM_DEPENDENCY_DIR:?Set verified bundle directory}" \
  RRM_DEPENDENCY_SHA256="${RRM_DEPENDENCY_SHA256:?Set approved bundle digest}" \
  PROJECT_DOCKER_REGISTRY=localhost/rrm-r69 VERSION=0.20.8-r69 CACHE_TAG=r69-local \
  ./airstack.sh images build -f "$rrm_r69_pkg/build.compose.yaml" --no-cache robot-desktop
```

Use a native Linux/amd64 builder. The base and named input context must be available to it. After a separately authorized build, verify image and underlay identities, installed ABI and package closure, native guard and plugin hashes, and M04A wrapper, mounts and fail-closed gate behavior per R67. Operational admission still requires exclusive SITL routing, independent monitoring and verified bounded containment/restoration. [R67 compatibility matrix](F00_SIL_M02_R67_HANDOFF.md) · [R61 lifecycle](F00_SIL_M02_R61_HANDOFF.md)

R69 left the protected recipe and held workspace unchanged. No SDK or colcon build, image pull or runtime action was performed. All F00 mappings, M01-SF01, historical evidence and RRM-transfer were preserved.
