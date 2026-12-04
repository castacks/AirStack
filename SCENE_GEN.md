# This branch: AirStack with the scene generator

Stock AirStack (`0.21.0-dev.15`, commit `bb7f183f6`) plus three things:

- `modules.repos` pins the module [`COA-SEI/asm_scene_gen`](https://github.com/COA-SEI/asm_scene_gen), which holds
  the procedural disaster scene generator. (`asm_mighty` is the pin the default stack adds on its own.)
- `.env` starts the module's launch script and names the scene and the asset library:
  `ISAAC_SIM_SCRIPT_NAME`, `SCENE_CONFIG`, `SCENE_GEN_ASSET_ROOT`.
- This file.

The generator's code, configs, tests and documentation are in the module, not here. The module carries no assets:
everything is read from the lab's Nucleus server, so `simulation/isaac-sim/docker/omni_pass.env` must hold working
credentials.

## Make a scene

```bash
airstack module sync                                  # fetches the pinned modules into modules/
airstack up isaac-sim                                 # generates SCENE_CONFIG and shows it
SCENE_CONFIG=urban_v2_small airstack up isaac-sim     # another preset
ISAAC_SIM_HEADLESS=true SNAP_DIR=/isaac-sim/.nvidia-omniverse/logs/scene airstack up isaac-sim
                                                      # no window; pictures land in ~/docker/isaac-sim/logs/scene
```

Presets are in `modules/asm_scene_gen/scene_gen/config/presets/`. To write a scene to a USD file without the
simulator, see the module's README.

The generator's earlier home, with its assets, developer tools and other launch scripts, is this repository's history
up to commit `6a371acaa` (2026-09-06), kept as tag `disaster-dataset-2026-09-06`. This branch replaced it under the
same name on 2026-12-04.
