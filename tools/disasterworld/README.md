# DisasterWorld Blender generator

Build a seeded urban or suburban disaster scene offline, inspect it in Blender and export a static OpenUSD stage for Isaac Sim. This tool runs independently of AirStack's existing scene module and benchmark policies.

## Check a scene plan

Use Python 3.11 or later and NumPy. Start in this directory. The checkout includes the urban debris index and the three suburban layouts used for planning.

```bash
cd examples/urban_quake/citykit
python3 world.py --plan-only --locality suburban --width 210 --depth 210 --layout 3 --seed 31 --terrain rolling --disaster fire --level 3 --survivor-count 0 --out runs
```

The supported disasters are earthquake, hurricane, tornado and fire. Use level 0 for an intact scene or levels 1 through 3 for increasing severity. Change the survivor seed independently of the layout.

## Build geometry and export

The large Blender packs, third-party material libraries, MakeHuman cast, survivor banks and rendered outputs are separate. Use Blender 4.5 LTS. From the same citykit directory, generate the packs for the locality you need. Keep the generated packs together. The full library build can require substantial disk space.

```bash
python3 suburbs.py plan --out results/suburban
python3 suburbs.py library --out results/suburban
python3 world.py --assets results --locality suburban --width 210 --depth 210 --layout 3 --seed 31 --terrain rolling --disaster fire --level 3 --survivor-count 0 --appearance original --out runs --usd
```

For urban packs use `python3 generate.py all --out results/city`. The [world guide](examples/urban_quake/citykit/WORLD.md) describes advanced controls, local assets, full scenes and validation. See [survivors](examples/urban_quake/citykit/survivors/README.md) and [optional material packs](examples/urban_quake/citykit/appearance/README.md) for asset requirements.

## Runtime fire

The USD exporter records actual failed openings and severely burned vehicle locations. In Isaac Sim, add the absolute path of this tool's `isaac` directory to Python's import path. Once the metric, Z-up stage has loaded, run the following before starting playback.

```python
import omni.usd
from dynamic_fire import attach
count = attach(omni.usd.get_context().get_stage(), max_sites=2, max_blocks=4096)
```

This activates the NVIDIA Flow extension when a new fire stage has eligible sources. The solver and emitters live in the session layer. The default budget allows up to two locations sharing a single 4,096-block pool. A window may have several emitters. Set `max_sites=0` to skip runtime effects. Other disaster types do not activate Flow. For a CPU-only OpenUSD composition check pass `activate=None` to `attach`. That check does not measure rendering performance.
