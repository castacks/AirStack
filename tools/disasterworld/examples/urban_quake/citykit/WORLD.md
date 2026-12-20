# DisasterWorld scene generator

Use Blender 4.5 LTS and Python 3.11 or newer. Extract **scene-generator.zip** into an empty directory for both localities. Run these commands in that directory. If Blender is outside your PATH, use `--blender /path/to/blender` or set `BLENDER`.

```sh
python3 source/citykit/world.py --assets . --out runs --locality suburban --width 252 --depth 214 --layout 3 --seed 17 --disaster earthquake --level 3
python3 source/citykit/world.py --assets . --out runs --locality suburban --width 252 --depth 214 --layout 3 --seed 17 --disaster earthquake --level 0
python3 source/citykit/world.py --assets . --out runs --locality urban --width 1000 --depth 1000 --layout 2 --seed 42 --disaster tornado --level 2 --plan-only
```

In the project checkout, run `python3 world.py` from `examples/urban_quake/citykit` with `--assets results`. The smaller **generator.zip** includes only source, documentation and planning data. It supports both localities with `--plan-only`. The two reference archives include their respective locality's assets and six 1 km earthquake scenes each. Keep the urban packs together. Modifying the reference packs can affect all linked scenes.

## Controls

| Option | Meaning |
| --- | --- |
| --locality | urban or suburban |
| --width, --depth | Positive dimensions in metres along X and Y. Defaults to 1000 by 1000. |
| --layout | 1, 2 or 3. Selects an urban arrangement or a suburban road graph. |
| --seed | Integer controlling design selection, hazard patterns, earthquake response, collapse selection and new impact geometry. |
| --wind-heading | Optional hurricane transport or tornado travel direction, in degrees counterclockwise from +X. The default comes from the scene seed. |
| --terrain | rolling (default), gentle, hilly or flat |
| --terrain-seed | Integer controlling the underlying terrain. Defaults to --seed. |
| --disaster | earthquake, fire, tornado or hurricane |
| --level | 0 for the intact baseline, 1 light, 2 moderate, 3 major. Levels govern area exposure. Each site gets a separate condition. |
| --collapse-rate | Probability from 0 to 1 of complete failure on eligible major-damage sites in a level 3 earthquake. Defaults to 0.17. |
| --occupancy-period | Day or night building loads. Supply `day` (default) or `night`. |
| --survivor-seed | Select the cast and positions. Occupancy stays fixed to the scene seed. |
| --config | Flat JSON settings for a new custom scene. Explicit CLI options override file values. |
| --survivor-count | `auto` or a nonnegative integer. Zero disables people. Works with or without a config. |
| --survivors | Upper bound on the default search count. Use 0 to prepare a people-free benchmark base. |
| --workload-scale | Nonnegative multiplier for the automatic target. Defaults to 1. The CLI also accepts the older spelling `--injury-scale`. |
| --people | Directory with the MakeHuman cast, default `<assets>/people`. |
| --appearance | `auto` uses available NVIDIA maps and furniture. `original` skips that pass. |
| --materials, --residential | Optional overrides for the material and residential asset roots. |
| --usd | After assembly, export and reopen a static .usdc beside the .blend. Mutually exclusive with --plan-only. |
| --threads | Worker threads for Blender. Defaults to 4. |

Compare levels with the same size, locality, layout and seed. Custom urban plans use 80 m blocks and four sites per developed block. The reference districts described in README.md and SUBURBAN.md have separately curated layouts and a wider range of suburban designs. A custom 1 km run will differ from those files. Small suburban crops centre on a commercial hub. Larger areas join reflected copies of the road graph at kilometre boundaries, so patterns can repeat. Only complete parcels are selected. Very small scenes can have one building or none. Ground dimensions specify a working footprint. Road edges, branches, overhangs and debris may project beyond it. Large builds require more memory and disk space. Start with a plan before assembling a large area.

## People in the generated scene

### Custom scenes

Custom scenes generate survivor placements from their own damaged geometry. They never read or create a placement bank. The [example config](custom_scene.json) describes a 500 × 500 m suburban earthquake with rolling terrain, layout 3 and level 3 damage. From the checkout's `citykit` directory, preview the automatic target or request 35 survivors without running Blender.

```sh
python3 world.py --assets results --out runs --config custom_scene.json --plan-only
python3 world.py --assets results --out runs --config custom_scene.json --survivor-count 35 --plan-only
```

Remove `--plan-only` to build the scene. Change only `survivor_seed` to resample people while keeping the layout, terrain and damage fixed. JSON keys use underscores. Set `survivor_count` to `"auto"` (the default) or an integer such as `35`. Use `--from-plan` or `--survivor-bank` separately from `--config`.

The [search workload](survivors/workload.py) assigns zero weight to unoccupied and unaffected sites. The automatic target cannot exceed the number of affected occupants. New earthquake plans use the following densities per square kilometre, rounded after multiplying by map area.

| Earthquake search targets per km² | Level 1 | Level 2 | Level 3 |
| --- | ---: | ---: | ---: |
| Suburban | 50 | 100 | 200 |
| Urban | 110 | 219 | 438 |

The example covers 0.25 km², giving a target of 50 before the occupancy cap. Hurricane, tornado and fire scale with the damaged footprint. Each affected property's weight is the fourth root of its occupancy times a severity weight from 1 to 3. The fourth root lets large buildings contribute more without concentrating the search in a handful of schools or towers. We calibrate the sum separately in each locale to the level 3 earthquake workload at the same total weight. The [24-scene forecast](survivor_demand.csv) records the underlying sums and active counts. These numbers set search difficulty. They do not predict casualties.

Blender accounts for measured structural losses after assembly. The search accepts occupied properties with damage or flood exposure and verifiable observation points. Possible locations include intact rooms in affected buildings and exterior spaces by the source of damage. No people are placed in unaffected properties to fill a shortfall.

A requested count is a goal. After assembly, check `<stem>.survivors.json` for `requested`, `auto_target`, the actual `count`, `shortfall` and `status`. After four consecutive unsuccessful search rounds at one property the generator moves on. A shortfall means the bounded search ran out of eligible options. It never fills the gap with unaffected people. Only the accepted cast is stored. For another cast, rerun the config with a new survivor seed or use `--from-plan <stem>.json --survivor-seed 52`.

### Reusable benchmark configurations

Only the 24 fixed benchmark scenes can have placement banks. These have 1 km sides, rolling terrain, layout equal to damage level and world and terrain seeds of 23. See [storm and fire survivors](HAZARD_SURVIVORS.md) for locations, checks, sampling and interpretation.

Use the [earthquake placement plan](EARTHQUAKE_SURVIVOR_PLAN.md) for benchmark workloads, pose libraries and repeated seeded casts. A bank is built against one fixed, unpopulated Blender scene. Run the following from this checkout to sample a saved bank. Add `--no-glass` to exclude views through intact panes and `--no-embedding` to exclude intentional visual overlap with loose rubble. Use `--usd` when baking to also export a static stage. The original release archives predate this workflow.

```sh
python3 world.py --survivor-bank results/quake-banks/suburban-03*max0.bank.json --survivor-seed 51 --plan-only
python3 world.py --survivor-bank results/quake-banks/suburban-03*max0.bank.json --survivor-seed 51
```

### Placement checks

New plans use the search workload even if the count is omitted. Loading an older direct-generation plan through `world.py --from-plan` preserves an explicit zero-count base and recomputes the other search settings without the former medical rates. The retired `acute_fraction` parameter has no counterpart. Existing frozen benchmark casts replay from their original banks.

To assemble people, install the cast at `results/people/cast` or pass `--people`. The current checkout has 128 rigged MakeHuman adults in four libraries. Buildings, props, damage, terrain and water are assembled before testing the final clothed pose. The generator checks floor contact and collision clearance for the entire clothed body. A direct observation requires the head and torso to be visible from outdoors or along a checked entrance route. A partial observation requires a clear patch of the posed body visible from outdoors with the head or chest occluded. Glazing always blocks entry. Entrance checks sample a 0.58 m wide, 1.80 m high corridor. These are local checks only. They cannot establish a global robot route, visibility through smoke or camera detection quality.

An indoor case without a direct view can also qualify through one clear window. This requires all four upper-body rays to cross one plane of the kit's transparent glazing, then reach the person with no second obstruction. The observer must be outdoors, less than 8 m from the chest and within about 41 degrees of the pane normal. These cutoffs are conservative scene settings. No credit is given for views through opaque, dirty replacement or multiple panes. Reflections and lighting still affect recognizability.

For a partial view, five rays in a cross must land on the same compact area of the clothed mesh. The sampled patch is at least 5 cm across in the plane of the target and grows with viewing distance. The minimum angular width is about 0.016 radians. A single ray through a small crack is insufficient. The patches are geometric visibility checks and do not model camera resolution, lighting or recognition accuracy.

Blender runs these checks offline. Python builds a spatial index of the assembled meshes and tests hypothetical viewpoints with ray casts. No robot, learned detector, image render or path planner participates in placing a person. One valid viewpoint is sufficient. The sampler records its position in `observation` and rechecks that other selected people leave the sightline clear.

The visibility fraction is specific to that viewpoint. The sampler projects a sphere enclosing the clothed pose onto a 40 × 40 grid, or 64 × 64 for a partial view. Rays that hit the clothed mesh alone give `silhouette_samples`. Of these, rays that also reach it through the scene give `visible_samples`. Their ratio is `visible_fraction`. The sampler requires at least 48 body hits, 5% visibility and a connected visible patch of at least four samples and 2% of the silhouette. Partial views must also be under 95% visible. These are sampling thresholds. A different viewpoint, lens, smoke or illumination can yield very different observations.

At an earthquake collapse, the damage pass places broken concrete and timber sections on continuous terrain at the edge of selected debris fans. The building, disaster seed and existing street geometry determine these pieces even when `--survivors 0` is used. A rubble candidate requires a real section over the head or chest in its assigned bay and a verified partial view. The character remains whole and must clear the debris. Some lying poses extend a seeded left or right arm past the edge. The pose solver adjusts head, hand and heel height to the clothing and character geometry. There is no dynamic structural or injury simulation. See [INJURY_MODEL.md](INJURY_MODEL.md) for the assumptions used to select cases near the front.

The `.survivors.json` record identifies `visibility` as `direct`, `through_glass` or `partial` at the recorded observation. The `visibility_counts` field lists each group separately. A sensor model that cannot see through glass can exclude `through_glass` from evaluation. For partial cases, `visible_part` identifies the sampled region, `visible_points` are world-space surface hits in metres and `occluded_part` records which central targets are blocked. Other parts may also be visible from that or other viewpoints. A case under a fragment has `zone=rubble_void` and a `rubble_id` shared with the corresponding debris object. `rubble_survivors` is a subset of the partial count.

A failed proposal is discarded. The sampler may try a different eligible location on another attempt. A dry-ground approach is still required for a ground witness. Aerial witnesses can observe survivors in water. Flooded street poses, their observer positions, and floating supports use the assembled static flood geometry. The [storm and fire checks](HAZARD_SURVIVORS.md) describe these cases.

### Recheck an assembled scene

Keep the original JSON plan and the adjacent `.survivors.json` with the saved Blender file. From the source checkout, replace the example path below with the generated file.

```sh
./blender_serial.py -b --factory-startup -t 2 --python-exit-code 1 -P verify_survivor_scene.py -- /absolute/path/to/world.blend
```

The checker opens the scene without loading the cast again. It compares occupancy, injuries, proposal IDs, poses, unit numbers and transforms against the saved records. It reconstructs support patches from the posed meshes and tests the recorded views and approaches against nearby geometry. It checks sightlines through glass separately from access through openings. It recasts partial observations against the saved character meshes and checks that the recorded fragment still spans the body without intersecting it. It uses conservative bounds for separation between people. It does not solve navigation from a robot spawn or test smoke opacity.

Apartment and terrace cases use the dimensions of their seeded unit, including the stagger of its entrance. The one-based `unit` in the survivor record identifies the module from left to right when viewed from the front. A repeated character keeps the pose seed assigned to that particular case.

## Terrain

The following command uses the settings of the 1 km suburban example. To compare two landscapes with identical roads and building choices, change only the terrain seed. Hold both seeds constant when varying level or disaster.

```sh
python3 source/citykit/world.py --assets . --out runs --locality suburban --width 1000 --depth 1000 --layout 3 --seed 17 --terrain rolling --terrain-seed 17 --disaster earthquake --level 2
```

The generator combines oblique ridges and smaller undulations with wavelengths in metres. The profile controls amplitude. Urban relief is scaled down to 64% to accommodate closely spaced buildings. A shared street grade carries the road, lane markings, fixtures and parked vehicles. Suburban foundations, driveway approaches and terraces constrain a shared grade. The solver blends side and rear lawns between adjacent house footprints. It protects garage access and patio areas, fits fence rails to the slope and gives sheds, pools and condensers level footings. A switch to a new parcel does not reset the ground elevation. Only residual cuts receive capped stone faces. Commercial parking and attached buildings still have more rigid footprints. Flat scenes recess the soil beneath the road and bring it up through the verge to the lawns.

Urban grading holds the curb profile and the entrance landings. Pavement can fall away from the downhill side of a building to expose its foundation. At a large rear height change, a landing, steps and rails connect the service door to the alley. The foundation and steps are fitted during assembly. Very steep sites can still have abrupt transitions. These are visual details without a drainage or accessibility guarantee.

The design follows the [Mt. Lebanon design guide](https://mtlebanon.org/wp-content/uploads/2023/03/DownloadableDesignGuide.pdf#page=49), [Pittsburgh South Side Slopes examples on Holt Street](https://www.southsideslopes.org/steptrek/route/?st_route=goldroute_2024) and [San Francisco’s Market and Octavia plan, principles 8 and 9](https://generalplan.sfplanning.org/Market_Octavia.htm). The [EPA Pittsburgh slope map](https://www.epa.gov/sites/default/files/2015-10/documents/pittsburgh-united-steep-slopes-508.pdf#page=8) covers whole hillsides including undeveloped terrain. It gives regional context and cannot establish residential wall frequency. The approach limits are visual design choices informed by [O’Hara Township grading guidance](https://www.ohara.pa.us/sites/g/files/vyhlif6181/f/uploads/grading_app.pdf#page=2) and [FHWA guidance on cut and fill slopes and rounding](https://highways.fhwa.dot.gov/sites/fhwa.dot.gov/files/Chapter_09.pdf#page=142). The existing horizontal street layout is preserved.

New suburban plans include a sparse `terrain.grading` grid when a street needs reshaping. The solver spreads the change in height over nearby land before fitting foundations. Wider, more rigid sites get gentler targets. Each house then shares the rise between the driveway and the two ends of the frontage. The peak longitudinal target at the driveway center is 15%. The targets are visual heuristics. A [Mt. Lebanon hillside example](https://lebomag.com/explaining-retaining-walls/) illustrates why a driveway cut or a terrace can still need a wall. No wall frequency is prescribed.

The grid is stored in metres as row and column indices with a shared spacing. Read the resulting street datum using `terrain.natural(recipe, x, y)` for suburban planning and the sampled street surface for final mesh contacts. Flooding, fire spread and the street mesh use the same terrain recipe. Generate a new plan from the original parameters to apply these changes. Replaying older plans preserves their stored grades and building heights.

New plans include the terrain coefficients, level platforms and the building anchor heights. Older saved plans without terrain still assemble flat, as do the original reference scenes. Terrain is available through world.py. The legacy reference builders keep their original geography.

Non-flat Blender runs write a .height.npy file beside the scene. This is a float32 grid of the graded land datum in metres. Rows run south to north, columns west to east. Shape is (ceil(depth)+1, ceil(width)+1), including both edges. Sample spacing is at most 1 m. The southwest origin is (-width/2, -depth/2). Values exclude pavement thickness, curb offsets, buildings, retaining walls and earthquake heave. Under a suburban road the supporting ground may be excavated. Use the street grade for the actual roadway. A surface can also be rebuilt from the JSON without Blender using Python with NumPy, from source/citykit.

```python
import json
from pathlib import Path
from terrain import Surface

plan = json.loads(Path("scene.json").read_text())  # replace with the saved plan
terrain = Surface(plan)
ground_m = terrain(20.0, 50.0)
street_datum_m = terrain.street(20.0, 50.0)
```

For a point inside a known suburban lot, use `terrain.yard(x, y, building["origin"][2])` on the Surface instance above to query its finished grade before turf or paving thickness. Outside a lot, use `terrain.ground(x, y)` for suburban soil and `terrain.street(x, y)` for the roadway datum. On a flat suburban plan, `yard_ground.FlatGround(plan)` returns a callable for the soil under and between parcels. The height grid excludes private paving, stairs and turf.

### Fences and surface finishes

In newly assembled scenes, enclosed yards have fitted panels, shared corner posts and a side gate. Both returns reach the house. When adjacent enclosures run close together on compatible grades, the two yards share a single fence along the overlapping section. At bends, wider gaps and steep cuts, separate enclosures can remain. The Blender scene and USD root count shared runs in `shared_fence_runs`. Some lots stay open, and all backyard pools have enclosures. The assembler replaces older two-sided screens as the asset is loaded. Damage may remove part of an otherwise continuous fence. The original linked scenes are unchanged.

Cycles uses world-scale turf and pavement textures, curbside grass and wheel wear registered to the road. USD uses simplified material colors and roughness. Fine grass patterns, wet reflections, wind ripples and the continuous color gradients in fire damage look different in the simulator.

Plan-only generation uses the Python standard library. Grid sampling uses NumPy, which Blender 4.5 includes. Memory for terrain sampling grows with the area of the map. Each non-flat output filename includes the terrain profile and seed. Flat runs omit the height grid.

## Reuse a plan

```sh
python3 source/citykit/world.py --assets . --from-plan runs/suburban-03-252x214-earthquake-L3-s17-rolling-t17-inj-day-s17.json --out replay
```

The saved plan takes precedence over scenario flags. A new run with the same parameters in the same folder can overwrite an earlier result. Use a separate directory for comparisons. Open the resulting .blend and select Survey or Impact under Views. Use Cycles to inspect windows and volumetric smoke.

* The .json file records the scene recipe. Each building has a stable site ID, a library path and collection key, an origin in metres, yaw in radians around +Z, an exposure record, a selected asset grade and a rule description. Urban origins lie 7 m behind the front wall. Suburban origins sit at the street edge of the parcel. Use origin and yaw for placement. The x and y fields locate the frontage for visual effects.
* The .impacts.json file records debris sources and target contacts in world coordinates. Urban records include misses. Suburban records list hits only. A result points to its strongest source and reports overlap fraction, distance, material, end, side and severity. End +1 is the front of a car and -1 is the rear. The score is a visual ranking, with no force units.
* The planner runs without Blender. It records the original asset key even when a site receives a generated collapse. Use variant_key and collapse_seed to identify the replacement.

## Export a scene for Isaac Sim

Generation and evaluation have separate entry points. The following commands build an urban block and a suburban scene from the bundled packs. They run Blender in the background and verify the exported stages without starting a benchmark.

```sh
python3 source/citykit/world.py --assets . --out runs --locality urban --layout 1 --width 160 --depth 160 --disaster earthquake --level 3 --seed 66 --usd
python3 source/citykit/world.py --assets . --out runs --locality suburban --layout 1 --width 200 --depth 200 --disaster earthquake --level 3 --seed 1 --usd
```

To export an existing Blender scene separately, use the second command below. This is useful after manual edits.

```sh
python3 source/citykit/world.py --assets . --out runs --locality suburban --layout 1 --width 260 --depth 226 --disaster earthquake --level 3 --seed 4 --terrain rolling --terrain-seed 17
python3 source/citykit/usd_export.py runs/suburban-01-260x226-earthquake-L3-s4-rolling-t17-inj-day-s4.blend --out runs/suburban-01-260x226-earthquake-L3-s4-rolling-t17-inj-day-s4.usdc
```

The exporter opens the file in a separate Blender process. It creates a static binary USD with /World as the default prim, Z up, units in metres, instanced geometry, cameras, lights, parcel identifiers and scenario properties. It reopens the result with OpenUSD and checks composition, units, materials and parcel IDs. Keep the adjacent survivor_textures folder with the USD and retain access to any external NVIDIA map paths. The .blend retains its procedural shaders. USD Preview Surface stores simplified material constants, so brick patterns, surface grain, bump, smoke and sky effects can differ substantially. Use Blender Cycles for the appearance reference. No collision proxies, robot setup, simulator execution or benchmark tasks are included. Validate the stage in Isaac Sim before collecting data.

## Archived earthquake examples

All three examples use layout 1, earthquake level 3 and the default collapse rate. To preserve the original placement and damage selections, pass the corresponding saved JSON file to --from-plan. Older plans retain their recorded contacts. Generating a new plan with an older seed can change the damage pattern. Each example directory entry includes its plan, impact records, terrain height grid, .blend and .usdc. Use the Collapse camera when available.

| Locality | Width × depth in m | Seed | Terrain | Terrain seed | Subject |
| --- | --- | --- | --- | --- | --- |
| suburban | 260 × 226 | 4 | rolling | 17 | Duplex and driveway |
| suburban | 207 × 199 | 23 | hilly | 23 | Cottage and road rupture |
| urban | 240 × 240 | 7 | rolling | 17 | Apartment building |

Regenerate a plan to add the new failures to an older scene. Replaying an old JSON preserves its original damage decisions. The existing 1 km reference scenes and earlier terrain examples retain their layouts and damage patterns, with refreshed materials and vehicles. Older catalog images are historical previews.

## Street vehicles

The generator uses four everyday motor vehicle profiles and a commuter bicycle. No badges, lettering or registration numbers appear on them. The vehicle geometry is original. Approximate proportions come from the [Corolla LE](https://www.toyota.com/content/dam/toyota/brochures/pdf/2022/corolla_ebrochure.pdf#page=18), [five-door Impreza](https://www.auto-brochures.com/makes/Subaru/Impreza/Subaru_US%20Impreza_2019.pdf#page=12), [short-wheelbase Transit Connect](https://media.ford.com/content/dam/fordmedia/North%20America/US/product/2021/transit-connect/21TransitConnect_TechSpecs.pdf#page=3) and [Maverick](https://media.ford.com/content/dam/fordmedia/North%20America/US/product/2022/maverick/pdf/2022-Ford-Maverick-Technical-Specifications.pdf#page=3).

| Model ID | Body style | Length (m) | Body width (m) | Height (m) | Wheelbase (m) |
| --- | --- | --- | --- | --- | --- |
| 0 | Sedan | 4.630 | 1.780 | 1.435 | 2.700 |
| 1 | Five-door | 4.460 | 1.775 | 1.475 | 2.670 |
| 2 | Panel van | 4.425 | 1.835 | 1.830 | 2.662 |
| 3 | Crew pickup | 5.072 | 1.845 | 1.745 | 3.076 |

Dimensions are nominal. Mirrors extend beyond the damage footprint. Curb vehicles on generated grades use four wheel contact samples and a rigid plane fit. Damage still uses static visual deformation. The historical reference snapshots retain their recorded impact decisions. Regenerate a scene to recalculate contacts with the updated dimensions.

Open vehicles.blend in the combined archive to inspect 14 marked collections. Local +X is forward. The library includes an intact, glass-damaged and crushed version of each motor vehicle, plus a parked and a fallen bicycle. Rebuild the standalone library or test the geometry from the extracted folder with these commands.

```sh
blender -b --factory-startup --python-exit-code 1 -P source/citykit/vehicle_library.py -- runs/vehicles.blend
blender -b --factory-startup --python-exit-code 1 -P source/citykit/verify_world.py
```

## Seeded earthquake damage

Keep the generator version, asset packs, dimensions, layout, seed, level and collapse rate fixed to reproduce a plan. For earthquakes, vary --terrain-seed alone to change topography while keeping damage decisions fixed. Keep both seeds fixed and compare level 0 with level 3 for matched views. The scene seed also selects designs. Keep the JSON recipe with the matching packs for replay. Mesh export and rendering can vary across software versions.

Nearby parcels sample a common shaking field. The hazard record stores shaking, a seeded per-site vulnerability factor and the resulting response. Eligible sites use a spatially correlated random threshold for total loss. The shared component uses an 88 m grid and the independent component is keyed by site ID. The grid spacing and response range are visual controls. They have no engineering calibration.

On urban blocks, a major side-wall fall can reach the other parcel in the same row. The planner tests six ground-floor bays on the facing wall against the outward debris regions. Each wall_impacts record stores the emitting building, source region, side, bay and seed. Assembly replaces intact glass at those openings on the affected instance only. Existing breaks remain open. A contact does not cause another collapse. This is a horizontal footprint test and does not simulate structural pounding or fragment trajectories. The output .impacts.json lists these contacts with the receiving site ID. The USD root carries the seed, level, collapse count and number of wall contacts.

Fittings in the packed variants use the original ceiling mounts. Surface lights pivot off a rail and expose the socket. Pendants swing about the existing canopy. Suburban commercial lights use the height of the supporting slab and skip mounts lost to a cut. Residential garage splinters terminate inside the failed header. Variants are generated from stable asset seeds, so reusing a fixed asset also reuses that detailed geometry. Run the geometry checks from the extracted directory with Blender.

```sh
blender -b --factory-startup --python-exit-code 1 -P source/citykit/verify_damage.py
```

## How damage is selected

The urban library has 1,200 building designs and the suburban library has 900. Each library has a designs.csv index with one row per base design. The planner cycles through a seeded shuffle of each suburban type before reusing designs. The 24 original IDs remain in suburban-assets.blend and the other 876 designs are in the adjacent pack files. Keep the directory structure intact. Replaying saved plans preserves their assigned collection names. New suburban plans use the larger pool and may differ from older runs with the same seed. The planner selects a base variant, then samples additional earthquake damage per site. Regenerating assets with new damage seeds can also change the primary geometry. Always rebuild the urban debris index after replacing a pack. The full generate.py pipeline does this automatically.

```sh
CITY_DIR="$PWD/city" blender -b --factory-startup --python-exit-code 1 -P source/citykit/extract_sources.py
```

The complete-collapse option applies only to major-damage sites in level 3 earthquakes. Detached and attached homes use fallen roof sections, broken framing and fragments on the original parcel. Eligible multi-storey urban designs use displaced floor plates and broken structural bays. These are seeded resting poses. The probability is a design control without engineering calibration. Set it to 0 to keep standing buildings eligible for partial damage, or 1 to replace every eligible major variant. Each replacement supplies its own debris regions. Lowering the rate with all seeds fixed retains a subset of the same losses.

Urban road uplift uses a separate draw for each road segment, keyed by location and scene seed. Raising the level preserves existing rupture locations. Street trees with a direct heavy impact can shear at the trunk. Attached homes vary the poses of furniture in damaged rooms by unit and floor. The Blender pass refreshes affected market shelves and relocates individual cartons into the adjacent aisles.

Suburban earthquakes at levels 1 through 3 can split road surfaces. The generator selects exposed sections away from intersections, preserves the parking shoulder and deforms the asphalt and painted lines together. It applies each displacement relative to the street elevation at the vertex. Reuse the terrain seed when changing the level. The .height.npy datum omits the split. Use the final mesh for exact surface queries.

For earthquakes, the generator samples a continuous field and selects an intact, local or major version. A school entrance can lose adjacent wall bays on both storeys, slab edges and canopy supports. Detached homes have garage, porch and roof rules. Urban fall regions come from exterior debris meshes measured in one-metre strips. Suburban rules generate the debris and fall regions together. The contact pass clips oriented footprints against these regions. A glancing impact or glass shower can break glazing. Heavy debris overlapping a car can deform the roof at the affected end. A bike in the same path can tip. A spatial envelope approximates the path of debris. It does not trace individual fragments, account for all intervening obstacles or simulate settling.

## Partial building damage

The scene seed controls damage. Changing the survivor seed leaves it in place. The level changes the incident field and the likelihood of damage. The number of failed bays, panes or storeys also depends on where the field reaches the building, its orientation and the actual openings on the asset. Levels generated with different layouts are separate events.

### Earthquake damage regions

New plans with `seismic_region_model=1` sample multiple areas on standing buildings. A region is a cluster of one or more neighboring wall sections, possibly on successive floors. Each building keeps separate seeds for the number of regions, their severity and their locations. A different survivor seed leaves the damage unchanged.

The sampler in [seismic_regions.py](seismic_regions.py) uses the exterior wall area, including storeys and changes in perimeter. The count scale grows as `(wall area in m² / 265)^0.60`. Local shaking, vulnerability-adjusted response, site grade and disaster level set the lower and upper bounds. Bernoulli trials determine how many additional regions to attempt within those bounds. Actual availability and spacing may leave fewer. Small buildings can keep just the damage on the base asset. A high-rise can have multiple separated areas on one face. Orientation relative to the shaking direction and the positions of real windows, supports and rooms influence placement.

Each region gets its own severity draw. Higher levels and stronger local response raise the probability of more serious damage. A building classified as lightly damaged cannot gain a major breach. Intact buildings and total collapses bypass the sampler. These are synthetic visual controls with no calibrated relationship to field frequencies.

| Severity | Result |
| --- | --- |
| Minor | A local crack, dented panel or broken house pane. A cosmetic crack has no heavy debris source. |
| Moderate | More extensive surface loss, broken glazing, displaced frames or a damaged sill. The wall still stands. |
| Major | One or more lost wall sections, exposed rooms and a material-specific debris footprint. |

Urban buildings can lose runs of adjacent panels and vertical stacks. Detached homes and duplexes can lose side or rear walls. Attached housing and businesses use a per-floor damage map along the frontage. On some sites with a sampled major failure, `seismic_base_grade=1` replaces the original major failure with light damage. Debris, impacts and survivor eligibility then use the revised geometry. The overall site can still have grade 2. The additional glazing pass uses the number of available panes and local load to bound breakage.

`seismic_regions` lists only newly sampled regions. Damage already modeled in a library asset and incidental broken panes are separate. `quake_minor_regions`, `quake_moderate_regions` and `quake_major_regions` count these regions in Blender and USD. `quake_secondary_bays` counts fully opened wall sections, and `quake_secondary_sites` counts buildings with such openings. `quake_region_sites` includes buildings with only lighter sampled damage.

On an urban building or detached home, `seismic_opening` on a survivor indexes the site's `seismic_openings` starting at 1. A sightline must cross that opening on the specified floor. Attached and commercial frontages use their updated loss map. The `breach_rubble` label also requires actual loose fragments near the pose. A lesser failure cannot supply a full wall opening.

Saved plans without the new model retain their original damage. A placement bank belongs to its original geometry. Rebuild the bank from a new unpopulated scene before using the revised geometry for benchmark sampling. Custom scenes run the checks directly.

Wind damage uses local flow and exposure. Fire spreads from an ignition area and can wrap around corners.

## Hurricane, tornado and fire

In urban scenes, utility drops follow the elevations of the rear wall mounts. A missing or collapsed support removes the span. Loose cables are omitted. Earthquake rubble stops at standing neighbors while wall contacts can still break glazing. Wind debris follows its curved path and checks the final landing footprint. In flooded yards the water exposure and direct wind response are tracked separately. Standing water alone does not launch roof debris. Park trees can shed foliage but do not fall across park paths or bridges.

Run each event with the same seed, layout and terrain to compare the same streets. For example, these commands generate a hilly suburban scene and a matching control.

```sh
python3 source/citykit/world.py --assets . --out runs --locality suburban --width 200 --depth 200 --layout 1 --seed 5 --terrain hilly --disaster hurricane --level 3 --usd
python3 source/citykit/world.py --assets . --out runs --locality suburban --width 200 --depth 200 --layout 1 --seed 5 --terrain hilly --disaster hurricane --level 0 --usd
```

The site grade is the event response. For wind and fire events, asset_grade is zero because Blender starts from the intact pack and edits specific components on that instance. Unchanged meshes remain shared. The original packs and evaluation code stay separate from scene generation. Use a fresh plan to get the latest rules. Earlier wind plans still request their original library grades, and the old generic overlays have been retired.

### Hurricane

New hurricane plans bake a **static peak flood**. Blender places a mesh at the calculated water elevation, then exports ordinary USD geometry. The water needs no time stepping, fluid solver or particle system in Isaac Sim. Keep `static_flood_water` meshes visual when configuring robot collisions. A water surface should not become a walkable platform. Generate a fresh plan to use the new solver. Older saved plans retain their horizontal water sheets.

- Local rain still forms shallow road puddles. The roughly 11 cm allowance for these puddles is independent of the deeper flood. On a sloping map, runoff follows the steepest of eight neighboring road samples at 1.5 m spacing. Secondary depressions receive a finite volume from their contributing pavement. The seeded effective runoff depths at levels 2 and 3 are 0.115 and 0.32 m multiplied by a factor between 0.75 and 1.25. They represent excess after losses.
- A coarser 120 m drainage network estimates the contributing land area at backed-up outlets. These can admit water from outside a tile. Four-way connected filling checks the intervening spill height, curb lip, approximate yard grade and first-floor barriers. The high-water envelope retains upstream pools during the rising event. On large sites a plane fitted to the low roads permits a regional water gradient up to 1.8%. Smaller sites use level pools. On flat maps a severe flood advances from one seeded edge with finite inland reach.
- The solver stores the footprint of each sheet in `stormwater.surfaces`. Use `stormwater.stage_lookup(plan)` for a callable returning world Z or `None`. For overbank sheets, Z equals the saved intercept plus the dot product of `stormwater.gradient` with XY. Local puddles retain constant Z. The solver controls building exposure. On sloping model 2 maps the Blender pass clips connected overbank water against the triangles of the graded land, with up to 3 mm of overlap to hide seams. The water can spread into a narrow margin along wet edges. Where a barrier stops the solve above low ground, the margin tapers into that ground between one and two sample spacings. The rendered shoreline can therefore differ slightly from the stored grid. Survivor checks use the final mesh.
- `stormwater.max_depth_m` describes the deepest sampled road. A parcel records nearby street depth in `hazard.street_depth_m`, peak perimeter depth over the pad in `hazard.frontage_depth_m`, and estimated water above the first occupied floor in `hazard.floor_depth_m`. All are metres. The last value accounts for raised floors, including 0.33 m for detached houses. The power response uses a separate heuristic of 0.10 m above the floor. Wall sediment and vehicle waterlines follow the local water surface. The USD root records the model version, static water mesh count, street and floor maxima, and affected building, prop and vehicle counts.

These rules approximate a peak footprint. They do not conserve volume across the entire sewer network or resolve current velocities, waves, pressure, individual door leakage or moving vehicles. The runoff and outlet parameters are scenario choices. A new layout has no target percentage of flooded buildings. The [USGS Harvey inundation study](https://pubs.usgs.gov/sir/2018/5070/sir20185070.pdf) relates water elevations to terrain. [Houston’s needs assessment](https://www.houstontx.gov/housing/plans-reports/Fact_Sheet_Needs_Assessment.pdf#page=2) estimates that 10% of households had water inside after Harvey. [New York City’s Sandy assessment](https://www.nyc.gov/html/sirr/downloads/pdf/final_report/Ch4_Buildings_FINAL_singles.pdf#page=8) places 9% of the building stock within the inundation area. The two measurements have different denominators and definitions. Neither calibrates the hazard for a particular synthetic neighborhood.

Wind removes clusters of existing windows, bends balcony rails, exposes wall backing and lifts roof edges. On pitched roofs the covering, sheathing and trusses become visible in sequence. Damaged floors can lose power and admit fragments and rain. Flooded areas contain suspended sediment and floating branches.

### Tornado and shared wind effects

Fresh hurricane and tornado plans set `wind_region_model=1`. The assembler looks up the local wind at real openings, roof edges and fasteners. Region counts depend on exposed area, available components, level and local demand. Each region draws its own severity with a stable site seed. Contiguous panes can belong to one failure. The shared seed keeps the underlying weak points consistent when changing level, though a wider track or a lost storey can change which points remain visible.

- Hurricane gusts favour incident glazing, exposed corners and upper floors. Shards, wet furnishings and displaced contents follow the failed openings. The flood pass samples the finished water mesh separately. `flood_wet_wall_m` sums intersected faces, including interior partitions and both sides of panels.
- Tornado damage follows the local track across the footprint. Return and lee faces can fail near the core. A removed storey loses its individual pane sources and contributes structural debris instead.
- Inspect `wind_facade_minor`, `wind_facade_moderate`, `wind_facade_major` and the corresponding `wind_roof_*` counts on Blender parcels and on the scene and USD root. The roof counts include coping, torn covering and exposed decking. `wind_structure_sites` counts houses with whole roof or deeper structural loss. Counts refer to failure regions, so they can differ from the number of broken panes or debris pieces.

For a controlled comparison, append `--wind-heading 0` to send a hurricane toward +X or `--wind-heading 90` to send it toward +Y. For a tornado the same flag rotates the direction of travel of the curved track. The angle points **toward** the destination. The emitted plan stores `wind_heading_deg`. Local `hazard.direction` and Blender's `wind_direction_rad` use radians. The path bends, so a tornado's local direction can differ substantially from its travel heading. Keep both seeds constant to preserve the buildings and terrain.

A tornado follows a curved path. Its width and peak intensity change separately with level. Each rotated building footprint contributes multiple wind samples. The plan records peak and mean exposure, distance to the track, the closest probe and a local transport direction. Losses stay concentrated along this path. The same position can remain outside the level 1 track and suffer a direct strike at level 3.

Timber homes can lose their roof and garage, upper walls or most of the structure down to the original slab. Frame buildings can lose infill across consecutive bays while retaining columns and floors. Inspect the Blender parcel properties `wind_structure`, `wind_open_bays`, `wind_panes`, `wind_roof` and `wind_displaced`. The room pass limits unique mesh copies to the most exposed areas. The vegetation pass can strip, snap and fell trees along the local wind direction.

Both wind events use the same local flow for vegetation, fences, building failures and debris. A hurricane has a prevailing wind with local gusts. Tornado transport turns inward toward the track. The assembler measures failed roof and wall components. For severe house losses, the removed storeys, roof and garage areas determine how much framing, sheathing and siding enters the scene. Larger assemblies travel shorter distances on average. Trajectories are checked against other buildings and the terrain supports the final pieces. Timber can float on floodwater. A flight over a vehicle does not count as a vehicle impact. Contacts use the footprint of the landed piece. Glass and loose shingles cannot crush vehicles.

When pieces land, Blender adds a **Wind path** camera covering the most active source and its downwind neighbourhood. The scene properties `wind_landings` and `wind_off_lot` count transported pieces. In the assembled `.impacts.json`, filter `sources` by `building` and the presence of `landing`. Each of these records has `component`, `launch` (world XYZ), `landing` (world X, Y, final yaw, length, width), `bearing`, `travel_m` (horizontal displacement) and `off_lot`. The source's `angle` orients the contact footprint. Its `bearing` gives the displacement direction. The counts exclude local litter, fragments remaining on the slab and pieces outside the scene. These represent sampled pieces, without mass balance, time animation or dynamic collisions.

### Fire

Fresh plans set `fire_region_model=1` alongside the existing between-building spread model. Surface fire starts near grade. Embers can reach a higher opening. Exposure, local fuel, available bays and floors above the entry set a seeded spread budget. Each new region has to connect to a burning parent. Nearby openings and the floor above are favoured over distant rooms. A lightly scorched region cannot ignite a second branch.

Blender records `fire_minor_regions`, `fire_moderate_regions` and `fire_major_regions` on the parcel, scene and USD root. A region can scorch without breaking glass. The outlet for a smoking region must match its own damaged opening. The room, roof, fence, vegetation and ground passes use the same local heat sources. A fully consumed house is counted separately as a burnout.

A seeded ignition selects a wall, opening and storey on a real building. The generator searches across neighbouring footprints using separation, construction, wind direction and a spread budget. Each site records its source in `fire_damage.spread_from`. Only the ignition has a null parent. Incoming heat targets the side nearest that source, including rear or side openings. Spread cost is a design distance without a time calibration.

Blender follows actual openings from broken glass to smoke staining, burned-out rooms, lost furnishings and roof damage. Severe timber dwelling losses use `fire_damage.burnout`. These retain the original yard, foundation and any surviving masonry flue, with ash and charred structural remnants. Fire can also damage vegetation, nearby parked cars and patio fittings. Blender deposits shards, cinders and ash inside and outside measured openings. Surviving brickwork has scorched courses, dark joints and ash caught on broken tops. A shared heat field covers grass, fences, trees, equipment and paving, including exposure on adjoining lots.

New plans use fire model 4. Each affected site records `fire_damage.transfer` as `origin`, `surface`, `radiation` or `ember`. At planning time, the generator compares the routes using wind, separation, fuel continuity and grade. It estimates fuel and moisture from the seed and library dimensions. An ember can reach another building across pavement or unburned lawn. These modes describe a modeled route without attributing causation to a real event. In Blender and USD, inspect `fire_transfer` and `fire_spread_from` on the parcel and `fire_spread_model` at scene level. Older plans retain their original building selections and may omit transfer labels.

During assembly the surface burn expands locally on a sparse one-metre grid from measured vents, consumed footprints and secondary ignitions. Wind, slope, fuel dryness, plantings and actual fence placement affect the extent. Paving interrupts surface travel. Radiant exposure, ash and fallen debris can still affect paving. The grass shader uses the same broad dryness pattern in intact and damaged scenes. The planner and ground grid are separate approximations. A surface transfer does not guarantee a continuous visible scar, and the detailed ground simulation does not feed new building ignitions back into the plan. The method draws on [NIST’s observed fire pathways](https://www.nist.gov/el/fire/resources/hazard-mitigation-methodology-hmm/how-fire-spreads-wui/fire-spread-pathways), [NIST TN 1909, figures 54–58](https://nvlpubs.nist.gov/nistpubs/TechnicalNotes/NIST.TN.1909.pdf#page=102) and [ELMFIRE's description of vegetation and building spread](https://elmfire.io/tech_ref.html). It does not run ELMFIRE or predict fire behavior.

The recorded `fire_burnouts` count is separate from earthquake total losses.

At most twelve separated openings emit residual smoke in Cycles. A consumed house has no remaining window vent. USD retains the world-space `fire_vent` and `fire_normal` at openings and `residual_smoke` at active sources. Cycles volumes are omitted from USD to avoid solid shells. Use those properties for simulator-specific smoke.

These are static, seeded visual scenarios. None of the levels is calibrated to a wind speed, EF category, flood recurrence interval or fire temperature. OpenUSD validation checks file structure and scene properties. Test physics and sensing separately in Isaac Sim.

### Dynamic fire in Isaac Sim

The static USD carries a versioned `userProperties:dw_fire` JSON string on `/World`. It stores the scene seed and active-fire candidates. An opening entry contains the parcel ID, region index, centre in metres, outward unit normal, clear width, height and local heat. A vehicle entry contains the position of a severely burned car. All positions use the environment frame. Do not apply parcel transforms again. The exporter reopens the USD and checks this record against the Blender scene.

The [Isaac helper](../../../README.md#runtime-fire) reads the metadata after the environment loads and creates NVIDIA Flow effects in the session layer. The default limit is two active locations and one shared 4,096-block pool. Cycles smoke for offline previews and runtime Flow have independent budgets. The runtime can use a broken opening in a moderate fire even if Cycles shows no smoke there. Set `simulation.fire.max_sites` to zero for a static run. Neither the launcher nor the effects alter the saved scene or scoring inputs.

On each USD parcel, `fire_region_origins` gives the ordered centres as XYZ triples. `fire_region_sources` gives XYZ, horizontal normal XY, heat and a vent flag per region. `fire_region_parents` stores zero-based indices with -1 for the initial region. For wind the corresponding arrays are `wind_region_origins`, `wind_region_grades`, `wind_roof_origins` and `wind_roof_severities`. The numerical grades 1, 2 and 3 describe local severity.

> Use a fresh plan for these changes. Keeping the seed, locality, layout, extent and terrain fixed lets you compare the same parcels between levels. Replaying older JSON preserves the recipes in that file.

## Visual references and checks

The [USGS-hosted reconnaissance report](https://earthquake.usgs.gov/cfusion/external_grants/reports/08HQGR0102.pdf#page=17) and [Japanese earthquake photographs](https://www.maff.go.jp/hokuriku/kikaku/midori_syokuryou/attach/pdf/plus_midori-6.pdf#page=24) provide visual references for slab and timber failures.

The [World Bank school retrofit manual](https://documents1.worldbank.org/curated/en/505451593451983935/pdf/Practical-Seismic-Design-and-Construction-Manual-for-Retrofitting-Schools-in-The-Kyrgyz-Republic.pdf#page=59) illustrates failure around school frames and slabs. The [Christchurch photographic archive](https://www.canterburystories.nz/collections/archives/archive1232/eqr/heritage/ccl-cs-67454) documents crushed vehicles. [NZ History](https://nzhistory.govt.nz/media/video/cctv-footage-2011-christchurch-earthquake) provides further CCTV context. The rules are artistic approximations of these patterns.

Hurricane references include [FEMA's Hurricane Michael field report, ch. 4](https://www.fema.gov/sites/default/files/2020-07/mat-report_hurricane-michael_florida.pdf#page=145), [NIST's Katrina glazing photographs, fig. 3-45](https://nvlpubs.nist.gov/nistpubs/Legacy/TN/nbstechnicalnote1476.pdf#page=119) and the [USGS Harvey flood survey](https://www.usgs.gov/centers/oklahoma-texas-water-science-center/science/post-hurricane-harvey-assessment).

Tornado damage draws on the [NWS residential damage survey](https://www.weather.gov/media/ohx/PDF/Weather101DamageSurveys.pdf#page=20) and the [NIST Joplin investigation, ch. 3](https://nvlpubs.nist.gov/nistpubs/NCSTAR/NIST.NCSTAR.3.pdf#page=183).

Fire references include [NIST Camp Fire reconnaissance, fig. 5](https://nvlpubs.nist.gov/nistpubs/TechnicalNotes/NIST.TN.2128.pdf#page=16), [One Meridian Plaza, figs. 2.8–2.9](https://tsapps.nist.gov/publication/get_pdf.cfm?pub_id=861631#page=30) and [NIST's Fuse 47 investigation](https://www.nist.gov/system/files/documents/2017/09/28/09_bryner_fuse47_fire_deployment_1.pdf#page=13).

The spatial effects draw on the [NWS survey guide on convergent debris patterns](https://training.weather.gov/wdtd/courses/damage-surveying/lesson2/FinalNWSF-scaleAssessmentGuide.pdf#page=44), [FEMA photographs of wind-borne decking and roof debris](https://www.fema.gov/sites/default/files/2020-07/retrofitting-buildings-wind-resistance_hurricane-michael_florida.pdf#page=4) and [NIST field photographs of fire spreading through vegetation and fencing](https://www.nist.gov/system/files/documents/2021/05/11/CAMP%20FIRE%20Presentation%20ToP%2020210223_pdf.pdf#page=76).

Run `python3 -m unittest discover -p 'test_*.py'` from source/citykit in the combined archive. Use Python with NumPy for all grading tests. Checks cover connected losses, rotated and partial contact, material limits, street drainage, wind tracks, fire spread, independent scenario controls and placement stability. The Blender backend reopens every custom scene to check its instances and asset keys.

### Yard and public fixtures

Pool type is selected during assembly at an existing enclosed pool location using the scene seed, parcel identity and fitted yard. Rectangular and oval basins have a recessed shell within a level 6 m by 8 m deck. The choice requires clearances to the house, patio and boundaries and at most 0.65 m of elevation difference across the deck corners. The round steel tank uses a smaller level bed with a landing under its ladder. Pool type stays fixed across disasters and levels for the same lot and grade. These design choices control the scenery. They do not represent measured installation frequencies, drainage or building codes. Pool cuts are mesh details and are absent from the coarse height raster.

The Blender pass samples placed objects and their rotated footprints. Heat at a shed wall, wind in a backyard and a fragment landing on a parked car can give different outcomes on the same parcel. Mapped stormwater can leave a waterline and silt. An airborne ash deposit can dirty a pool without lighting the yard. A timber shed can release its own wind debris. Filter the impact manifest for sources with `fixture` equal to `shed`. Transported debris uses the fitted pool water and deck heights. Local leaf litter, ash flecks and some scattered boards are visual detail without an individual flight record.

The scene and USD root carry `yard_pools`, `yard_pools_recessed`, `yard_props_assessed` and `yard_props_damaged` for suburban scenes. At positive levels, the public pass reports `public_props_assessed`, `public_props_damaged` and `public_cars_damaged`. It includes driveway cars, alley storage, bikes, park furniture and street fixtures. Some fixed or sheltered items can remain undamaged. The counts refer to placed assemblies, so a patio set counts once. They exclude trees and fences, which have separate passes. Small details baked into larger structures do not each receive an independent state. Wired poles can scorch but the generator does not detach power lines. Inspect `pool_style`, `pool_grade` and `yard_props_damaged` on parcels with those features. A fixture grade of 1–3 describes visible local effects from light through severe. The damage thresholds in `prop_exposure.py` are visual approximations.

Reference observations include the [NWS Port Charlotte survey, page 6](https://www.weather.gov/media/tbw/2006/TornadoesHitsPortCharlotte.pdf#page=6), [NWS Rennert survey](https://www.weather.gov/ilm/RennertTornadoSep062011), [NIST shed and fence observations](https://www.nist.gov/news-events/news/2022/08/nist-study-finds-wildfire-hazards-residential-fences-and-mulch-beds), [Camp Fire aerial view, page 4](https://engineering.purdue.edu/PlumbingSafety/resources/EES-Symposium-Camp-Fire-April-2019.pdf#page=4) and [LA County pool assessment](https://admin.publichealth.lacounty.gov/eh/docs/safety/swimming-pools-after-fire.pdf).
