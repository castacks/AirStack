# RRM-C001-F00 — M02-SIL-R95

**2026-12-07 UTC · BLOCKED — ESSENTIAL LOCAL ASSET ROOT.** Predecessor R94 at `32b46355f`. Kit/GPU startup, observed isolation and scoped cleanup passed. Scene load failed. Materials, initialized pause and physics-time stability remain incomplete. [R94 result](../F00-SIL-M02-R94/EXECUTION_RESULT.md)

## Root cause and inventory

R94 completed Kit startup, then the existing single-vehicle launcher imported `pegasus.simulator.params` before resolving `ISAAC_SIM_SCENE`. At module load, line 41 of `params.py` calls the pinned Isaac Sim 5.1 `get_assets_root_path()`. That lookup reads `/persistent/isaac/asset_root/default` and synchronously calls `omni.client.stat` on its `/Isaac` and `/NVIDIA` children. The unset launch override left the image default at the remote Isaac 5.1 S3 URL. The first lookup stalled and raised before the local USD was opened. Changing the scene reference cannot address this import ordering. [R94 foreground failure](../../evidence/F00-SIL-M02-R94/kit-foreground.log#L516)

| Dependency | R95 offline finding |
|---|---|
| Isaac Sim 5.1 root with `Isaac/` and `NVIDIA/` siblings | No verified root found in the inspected mounts or pinned image. The image's other `Isaac` and `NVIDIA` directories are UI icons and lidar configuration, respectively. The native client returned `ERROR_NOT_FOUND` for both children beneath the actual /rrm/scene mount. An authenticated, provenance-checked 5.1 asset root containing both namespaces and relevant dependencies is required. |
| `Isaac/Environments/Grid/default_environment.usd` and relative textures | Exact bytes exist in the R87 scene bind, with unchanged hashes. The recovered files can populate that subtree without substitution. Packaged OmniPBR remains in the pinned image. |
| Default Pegasus ZED camera after world setup | The existing launcher enables camera by default. Its sensor graph authors an absolute remote reference to `Isaac/Sensors/Stereolabs/ZED_X/ZED_X.usdc`. The file was absent from the inspected image and scene bind. The root setting does not rewrite this URL. Retaining the camera path requires that exact USD and its reference closure plus a reviewed local reference, or a separately PD-approved scene-only launch scope. This second dependency was identified statically and was not reached in R94. |

## Minimal correction and checks

[local_asset_root.py](local_asset_root.py) is a prefix to the unchanged R91 stdin probe. It rejects an incomplete root and requires the restored Grid bytes before calling Kit. After `SimulationApp` returns, before Pegasus imports, it sets the supported Carb setting and checks the installed resolver returns the same local path. The existing scene-import example uses that same setting at this point in startup. No protected files, Compose mounts, image, GPU, networking, UID/GID, capabilities, or Stage C/D configuration changed. A verified root can be staged beneath the existing read-only scene bind without a new mount. [Existing setting example](../../../simulation/isaac-sim/launch_scripts/example_multi_drone_scene_import.py#L24)

Network-disabled image diagnostics used UID/GID 1234 without Kit. The guard rejected the incomplete root. The positive test executed the pinned resolver functions with the real packaged Omni client and mocked Kit/Carb lifecycle against a synthetic local skeleton. Both stats succeeded locally and no remote path was called. This tests the supported setting and local resolver behavior. The synthetic NVIDIA marker stays outside the experiment and does not satisfy the asset gate. The SDK's structured logging warning was caused by the read-only diagnostic root filesystem. [Offline results](../../evidence/F00-SIL-M02-R95/offline.txt)

## Exact launch delta for a separately authorized retry

Use the R91/R94 bounded command, including the scoped Docker stop and PD-operated OSMO fallback. Revalidate the unchanged R93 isolation and all existing bind hashes. Stage an approved asset root, verified by source and file manifest, under `/rrm/scene/isaac-5.1` before release. Confirm the separate camera dependency for the selected launcher. Apply only these changes to the R91 Kit exec block:

```diff
-"${d[@]}" exec -i -e PLAY_SIM_ON_START=false "$id" /bin/bash --noprofile --norc -c '
+cat RRM/engineering/F00-SIL-M02-R95/local_asset_root.py \
+    RRM/engineering/F00-SIL-M02-R91/pause_probe.py |
+  "${d[@]}" exec -i -e PLAY_SIM_ON_START=false \
+    -e RRM_ISAAC_ASSET_ROOT=/rrm/scene/isaac-5.1 "$id" /bin/bash --noprofile --norc -c '
   [unchanged R91 foreground shell body]
-' < RRM/engineering/F00-SIL-M02-R91/pause_probe.py 2>&1 | tee "$run_dir/kit-foreground.log"
+' 2>&1 | tee "$run_dir/kit-foreground.log"
```

Require explicit local-root trace, Kit/GPU initialization, original scene load and positive material/texture resolution. Retain the R91 positive stopped-state and unchanged physics-time/step window, process exclusions, effective isolation, and scoped stop with generation-bound descendant absence. Keep each acceptance result separate. Do not attempt the launch while the asset inputs remain unresolved. No Kit, PX4, MAVROS, or other operational process was run in R95. No F00 verification row changes.
