# Simulation Scenes

AirStack uses one scene catalog for Isaac Sim, Microsoft AirSim (legacy),
and Project AirSim. Use `airstack up --scene <shortname>` to select a
catalog entry for the active simulator. You can also launch an unpacked
Project AirSim environment from [AirLab Nucleus](#project-airsim-airlab-nucleus-environments).

## Quick Example

```bash
# Isaac Sim: Pittsburgh Fire Academy from AirLab Nucleus
airstack up --sim isaac --scene pittsburgh-fire-academy

# Isaac Sim: an NVIDIA warehouse from the Pegasus catalog
airstack up --sim isaac --scene warehouse

# Microsoft AirSim (legacy): the Blocks UE4 scene
airstack up --sim airsim --scene blocks

# Project AirSim: the packaged UE5 neighborhood environment
airstack up --sim projectairsim --scene neighborhood
```

Passing an unknown scene — or one the selected simulator doesn't have —
prints a table of every available scene per simulator:

```bash
airstack up --sim isaac --scene blocks
# ERROR: scene 'blocks' is not available for Isaac (only: MS AirSim, Project AirSim). Available scenes:
# SCENE                      ISAAC                                  MS AIRSIM           PROJECT AIRSIM
# blocks                     -                                      blocks              blocks
# ...
```

The same table is available any time via:

```bash
python3 simulation/resolve_scene.py --table
```

## How It Works

The catalog lives in [`simulation/scenes.yaml`](https://github.com/castacks/AirStack/blob/main/simulation/scenes.yaml).
Each shortname declares the scene reference per simulator, so the same name can
exist for several simulators without ambiguity — resolution always follows the
simulator selected by `--sim` (or the active compose profile):

```yaml
scenes:
  pittsburgh-fire-academy:
    isaac:
      ref: omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/isaac-sim/pittsburgh_fire_academy.scene.usd
      stage_scale: 0.01      # this stage is authored in centimeters
  warehouse:
    isaac: Warehouse         # bare string = Pegasus catalog key (or a USD URL)
  blocks:
    msairsim: blocks         # fetch_scene.sh key (pre-built UE4 binary)
    projectairsim: blocks    # fetch_env.sh key (packaged UE5 environment)
```

`airstack up --scene` resolves the shortname host-side
(`simulation/resolve_scene.py`) and exports plain environment variables; the
simulator containers do the final loading:

```mermaid
flowchart LR
    A["airstack up --sim isaac --scene pittsburgh-fire-academy"] --> B["resolve_scene.py<br/>reads simulation/scenes.yaml"]
    B -->|Isaac| C["ISAAC_SIM_SCENE<br/>ISAAC_SIM_STAGE_SCALE"]
    B -->|MS AirSim| D["MS_AIRSIM_SCENE"]
    B -->|Project AirSim| G["PROJECT_AIRSIM_ENV"]
    C --> E["Pegasus launch script<br/>loads catalog key or USD URL"]
    D --> F["ms-airsim entrypoint<br/>fetches + runs the UE4 binary"]
    G --> H["project-airsim entrypoint<br/>fetches + runs the UE5 environment"]
```

The exported variables are ordinary launch config — they appear in the
effective launch config printout and can also be set directly (in `.env`, an
`--env-file`, or the shell) without using `--scene` at all:

```bash
# Bypass the catalog entirely: any Nucleus/HTTP USD URL works
ISAAC_SIM_SCENE="omniverse://my-server/My/Stage.usd" airstack up --sim isaac
```

| Variable | Simulator | Meaning |
|----------|-----------|---------|
| `ISAAC_SIM_SCENE` | Isaac | A Pegasus `SIMULATION_ENVIRONMENTS` key (e.g. `Warehouse`) or a USD reference (`omniverse://`/`https://` URL or `*.usd` path). Empty = the launch script's default (`Default Environment`). |
| `ISAAC_SIM_STAGE_SCALE` | Isaac | Scale applied to the loaded `/World/stage` prim. `0.01` converts centimeter-authored stages to meters; default `1.0`. |
| `MS_AIRSIM_SCENE` | MS AirSim | A `fetch_scene.sh` catalog key (e.g. `blocks`, `airsimnh`). Empty = `blocks`. Ignored when `MS_AIRSIM_BINARY_PATH` is set. |
| `PROJECT_AIRSIM_ENV` | Project AirSim | A `fetch_env.sh` catalog key (`blocks`, `neighborhood`, `landscapemountains`, `cityenviron`). Empty = `blocks`. Ignored when `PROJECT_AIRSIM_BINARY_PATH` is set. |

Fleets can pin a scene in their fleet file (`sim.scene`); a `--scene` flag on
the command line overrides it, with a log line noting the override.

## Scene Catalog

### Isaac Sim — Pegasus catalog

These map to Pegasus Simulator's built-in `SIMULATION_ENVIRONMENTS` (NVIDIA
Isaac assets, streamed from the Nucleus mount configured in `omni_pass.env`):

| Shortname | Pegasus environment |
|-----------|---------------------|
| `default` | Default Environment |
| `black-gridroom`, `curved-gridroom` | Black / Curved Gridroom |
| `hospital`, `office`, `simple-room` | Hospital, Office, Simple Room |
| `warehouse`, `warehouse-forklifts`, `warehouse-shelves`, `full-warehouse` | Warehouse variants |
| `flat-plane`, `rough-plane`, `slope-plane`, `stairs-plane` | Terrain planes |
| `exhibition-hall` | Exhibition Hall (NVIDIA cloud asset) |

### Isaac Sim — AirLab public stage

[Pittsburgh Fire Academy](#quick-example) is the public AirLab USD stage for
Isaac Sim. The default `omni_pass.env` uses the guest account. To browse the
stage, sign in to [AirLab Nucleus Navigator](https://airlab-nucleus.andrew.cmu.edu/omni/web3/)
with username `guest` and password `guest`.

```text
omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/isaac-sim/pittsburgh_fire_academy.scene.usd
```

The `pittsburgh-fire-academy` catalog entry applies a scale of `0.01` to
convert the stage's authored centimeters to meters. Set
`ISAAC_SIM_STAGE_SCALE=0.01` if you load the stage by URL.

### Microsoft AirSim (legacy) — pre-built UE4 scenes

These map to `fetch_scene.sh` keys; the pre-built binaries come from the
[AirSim v1.8.1 release](https://github.com/microsoft/AirSim/releases/tag/v1.8.1):

| Shortname | UE4 scene | Download size |
|-----------|-----------|---------------|
| `blocks` (also `default`) | Blocks | 135 MB |
| `neighborhood` | AirSimNH | 2.0 GB |
| `abandoned-park` | AbandonedPark | 1.6 GB |
| `landscape-mountains` | LandscapeMountains | 1.1 GB |
| `zhangjiajie` | ZhangJiajie | 840 MB |
| `africa-savannah` | Africa_Savannah | 1.1 GB |
| `msbuild2018` | MSBuild2018 | 754 MB |

Scenes download on first use into `simulation/ms-airsim/assets/scenes/`
(bind-mounted into the container). When `--scene` selects a scene that isn't
present locally, an interactive `airstack up` asks before downloading (the
binaries are large — hundreds of MB to several GB); a non-interactive run
proceeds and the container auto-fetches it inside the `airsim` tmux window.
You can also pre-fetch manually:

```bash
./simulation/ms-airsim/assets/scenes/fetch_scene.sh blocks
```

An explicit `MS_AIRSIM_BINARY_PATH` (pointing at any extracted UE4 binary)
always wins over `--scene`.

### Project AirSim — packaged UE5 environments

These map to `fetch_env.sh` keys; the packaged Linux environments come from the
[Project AirSim release](https://github.com/iamaisim/ProjectAirSim/releases)
named by `PROJECT_AIRSIM_RELEASE` (default `v1.1.0`):

| Shortname | UE5 environment |
|-----------|-----------------|
| `blocks` (also `default`) | Blocks |
| `neighborhood` | Neighborhood |
| `landscape-mountains` | LandscapeMountains |
| `city-environ` | CityEnviron |

Environments (0.9–3.3 GB each) download on first use into
`simulation/project-airsim/assets/envs/`, with the same flow as MS AirSim
scenes: an interactive `airstack up` asks before downloading, and a
non-interactive run lets the container auto-fetch inside the `pas` tmux window.
Every downloaded part is verified against the SHA-256 digest GitHub publishes
for the release asset. To pre-fetch manually:

```bash
./simulation/project-airsim/assets/envs/fetch_env.sh neighborhood
```

An explicit `PROJECT_AIRSIM_BINARY_PATH` (pointing at any packaged
environment's launcher) always wins over `--scene`.

### Project AirSim — AirLab Nucleus environments

AirLab hosts packaged Linux UE5 environments for Project AirSim, including
the ten RAVEN benchmark maps and the warehouse variants. Browse the
[AirLab Nucleus Navigator](https://airlab-nucleus.andrew.cmu.edu/omni/web3/)
using username `guest` and password `guest`.

```text
omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/airsim/
```

| Environment | Package folder |
|-------------|----------------|
| Abandoned City | `AbandonedCity` |
| Abandoned Factory | `AbandonedFactory` |
| Construction Site | `ConstructionSite` |
| Downtown West | `DowntownWest` |
| Fire Academy | `FireAcademy` |
| Military Base | `MilitaryBase` |
| Modern City Downtown | `ModernCityDowntown` |
| Retro Neighborhood | `Neighborhood` |
| Shipyard | `Shipyard` |
| Snowy Village | `SnowyVillage` |
| Abandoned Warehouse, day | `warehouse-day` |
| Abandoned Warehouse, night | `warehouse-night` |

Download the package folder from Nucleus Navigator and extract it under
`simulation/project-airsim/assets/envs/`. Keep the launcher, binaries, and
content in the same layout as the downloaded package. Use
`PROJECT_AIRSIM_BINARY_PATH` to select the launcher inside the container.

For example, from the AirStack root, launch the extracted Construction Site
package with its surveyed spawn position:

```bash
env_dir=simulation/project-airsim/assets/envs/ConstructionSite
chmod +x "$env_dir/AirStackScenes.sh" \
  "$env_dir/AirStackScenes/Binaries/Linux/AirStackScenes"

PROJECT_AIRSIM_BINARY_PATH=/project-airsim-env/ConstructionSite/AirStackScenes.sh \
  PROJECT_AIRSIM_SPAWN_ORIGIN=-27.2623,-0.522,0.22 \
  airstack up --sim projectairsim
```

For other packages, read `spawn_xyz_m` from `raven-scene.json` and use
`x,-y,-z` as the package's
[Project AirSim spawn origin](project-airsim/index.md#spawn-origins).
For the annotated benchmark and its installer, follow the
[RAVEN setup guide](https://github.com/castacks/RAVEN#setup).

## Using a Stage Directly in a Launch Script

The example Pegasus launch scripts resolve their scene from the environment,
so `--scene` needs no code changes. A custom launch script can do the same, or
pass any USD reference verbatim:

```python
from pegasus.simulator.params import SIMULATION_ENVIRONMENTS
from pegasus_app import PegasusApp, resolve_scene_from_env

# Honor `airstack up --scene` / ISAAC_SIM_SCENE, with a custom default:
env_url, stage_scale = resolve_scene_from_env(
    SIMULATION_ENVIRONMENTS, default_key="Warehouse")

# ...or hardcode a public stage by URL:
PegasusApp(
    env_url="omniverse://airlab-nucleus.andrew.cmu.edu:443/Public/AirStack/Stages/isaac-sim/pittsburgh_fire_academy.scene.usd",
    stage_scale=0.01,   # match the stage's metersPerUnit
    ...
)
```

## Adding a Scene to the Catalog

1. For Isaac: host the stage somewhere reachable by the container's Nucleus
   credentials — for team-wide scenes, a folder under
   `Public/AirStack/Stages/` keeps it guest-accessible. See
   [Export Stages from Unreal](isaac_sim/export_stages_from_unreal.md) for
   producing the USD.
2. Add an entry to `simulation/scenes.yaml`. Set `stage_scale` to the stage's
   `metersPerUnit` (`0.01` if authored in centimeters).
3. Verify: `python3 simulation/resolve_scene.py --sim isaac --scene <name>`,
   then `airstack up --dry-run --sim isaac --scene <name>`.

For MS AirSim, the catalog can only reference scenes `fetch_scene.sh` knows
how to download (the v1.8.1 release binaries); add the key to both files.
Project AirSim works the same way with `fetch_env.sh` (the packaged
environments of the Project AirSim release).

**Learn more:** [Pegasus scene setup](isaac_sim/pegasus_scene_setup.md) ·
[Spawning drones](isaac_sim/spawning_drones.md) ·
[Microsoft AirSim setup](ms-airsim/index.md) ·
[Project AirSim setup](project-airsim/index.md)
