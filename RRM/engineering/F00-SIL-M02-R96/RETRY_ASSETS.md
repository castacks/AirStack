# RRM-C001-F00 — M02-SIL-R96

**2026-12-07 UTC · READY FOR PD REVIEW — scene-only paused retry.** Predecessor R95 at `a3458dcee`. No Kit process was started.

## Verified asset scope

| Dependency | Source and resolution |
|---|---|
| Isaac Sim 5.1 local root | AirLab Nucleus `omniverse://airlab-nucleus.andrew.cmu.edu/NVIDIA/Assets/Isaac/5.1` returned real `Isaac` and `NVIDIA` namespaces. NVIDIA documents the same 5.1 root layout and local setting. The three complete pack parts total about 150 GB, so recovery was scoped to the paused scene. [NVIDIA download](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/download.html) · [Local setup](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/installation/install_faq.html) |
| Staged root | `/root/rrm-r87-scene.mlrFPUR9/isaac-5.1`, visible as `/rrm/scene/isaac-5.1` inside the existing read-only bind. It contains the exact R87 `Isaac/Environments/Grid/default_environment.usd` and its three textures, plus the genuine Nucleus `NVIDIA/Materials/Base/Metals/Chrome.mdl` and its three referenced local textures. The populated NVIDIA namespace is required by the installed resolver. This Chrome material is catalog content, and the Grid scene uses image-packaged OmniPBR. The staged subset does not represent the full 5.1 library. [Staged asset hashes](../../evidence/F00-SIL-M02-R96/ASSET_SHA256SUMS) |
| Pegasus import and world setup | R95's pre-import asset-root hook uses the native setting. The paused launcher uses the existing local `/rrm/scene/scene.usd` and the image's MDL library. Offline OpenUSD from R78 resolved the three textures and found the authored `OmniPBR.mdl` unresolved outside Kit. The pinned image contains the expected module and imports. Material compilation is a future live observation. [R78 scene analysis](../../evidence/F00-SIL-M02-R78/asset-closure.txt) · [R79 material inventory](../../evidence/F00-SIL-M02-R79/material-inventory.txt) |
| ZED X, independent of root lookup | Recovered `Isaac/Sensors/Stereolabs/ZED_X/ZED_X.usdc` via Nucleus and verified exact agreement with the launcher’s original S3 object, SHA-256 `fb45044c5ca6127d42ad8c2528b29ac160b5511274a47ad251291d4aa9ac0b4a`. Recovered the referenced anodized-black MDL and its three textures. Network-disabled OpenUSD reported no unresolved USD dependencies in the ZED file. The camera helper accepts a local `camera_usd` argument for a future camera-enabled run. The files are archived under `/root/rrm-r96-assets.5FraIjMr`, outside the runtime scene bind. |
| Vehicle and lidar boundary | Offline traversal found absolute remote material references in the bundled Iris USD and unresolved unselected OS1 variants in the inspected Ouster subset. These would require separate dependency closure for vehicle/sensor validation. They are outside the proposed scene-only retry. |

## Minimal launch change and validation

Insert [scene_only.py](scene_only.py) between the R95 prefix and the unchanged R91 probe in the stdin pipeline:

```diff
 cat RRM/engineering/F00-SIL-M02-R95/local_asset_root.py \
+    RRM/engineering/F00-SIL-M02-R96/scene_only.py \
     RRM/engineering/F00-SIL-M02-R91/pause_probe.py |
```

Keep `RRM_ISAAC_ASSET_ROOT=/rrm/scene/isaac-5.1` and `PLAY_SIM_ON_START=false`. Explicit launch delta is the empty vehicle list and disabled ZED and lidar. `PegasusApp` still creates the same World, loads and prepares the original scene, selects Stop, and runs the existing pause probe. Its vehicle spawn loop has no entries, so the ZED helper and absolute camera reference are unreachable in this path. No camera, lidar, or robot capability is claimed by EXP-001. The Grid material and stopped physics checks still apply. [R95 foreground command](../F00-SIL-M02-R95/RETRY_PREPARATION.md#exact-launch-delta-for-a-separately-authorized-retry)

Network-disabled UID/GID 1234 diagnostics read all eight staged files and verified hashes. The installed resolver functions using the real Omni client and a mocked Kit/Carb lifecycle resolved both real local namespace paths before the mocked Pegasus constructor. A constructor fixture confirmed the unchanged scene argument and empty vehicle list with both sensors disabled. These offline checks do not exercise Kit or prove runtime loading. The Compose render hash stayed `6ed504be03067310e9a89bd8726f4f5fd3730a1d297e658e232f5a0cccf9b483`. The pinned image, seven binds, UID/GID, capabilities, GPU, no-device mappings, routes and Stage C/D scope remain as previously reviewed. The only asset change is additive content inside the existing scene bind. [Offline verification and provenance](../../evidence/F00-SIL-M02-R96/offline.txt)

**Recommendation.** Review the scene-only scope for one separately released paused retry. Reverify the staged manifest before execution. Keep R94 Kit/GPU, observed isolation and scoped cleanup results. Obtain live scene, material, pause and physics-time evidence, confirm excluded processes and complete the scoped stop. No original F00 row changes. No Kit, robot or Stage C/D process ran in R96.
