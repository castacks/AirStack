# Hurricane, tornado and fire survivor placements

Use the [interactive report](results/hazard_visibility.html) for the 18 storm and fire scenes and the [earthquake report](results/quake-banks/earthquake_visibility.html) for the six earthquake scenes. The [workload forecast](survivor_demand.csv) covers all 24 scenes. Each square measures 1 km on a side. A level change also changes the layout.

## What the counts mean

The generator creates a search exercise. Every selected person is alive, injured and observable from at least one recorded viewpoint. It omits unaffected bystanders, fatalities and completely hidden victims. Neither the number of people nor the visibility distribution estimates the outcome of a real event.

The [workload code](survivors/workload.py) estimates daytime or nighttime attendance using the scene seed, building use, units, occupied floors and floor area. A supplied occupant count takes precedence. A site contributes no weight if it is unoccupied or unaffected. Its weight otherwise equals the fourth root of its occupancy multiplied by 1 for local damage or 3 for major damage. A major failure, burnout or swept slab receives the higher weight. For a flooded building the multiplier increases from 1 to 3 over the first half metre above its finished floor, with major damage still receiving 3. These are design assumptions. The fourth root limits the influence of a single crowded building.

For the three hazards, the automatic count is the rounded sum of site weights times the locale calibration and optional workload scale. Urban scenes use 438 / 3325.238149 and suburban scenes use 200 / 934.855328. The numerators are the fixed level 3 earthquake search counts. The denominators are the corresponding sums of site weights, reproducible with `python3 survivor_demand.py`. Zero exposure gives zero targets. Positive exposure gives at least one target, capped at the affected population. Each level 1 fire affects just one occupied building. The result is one active survivor in each of those maps even though the bank can offer several positions. A shortfall means the sampler exhausted compatible locations before reaching the request.

## Reproduce or change a cast

Each folder under `results/` named `hurricane-banks`, `tornado-banks` or `fire-banks` contains the six frozen base scenes, their `.bank.json` files and seed 23 assignments (`.draw.json`). Both level 3 examples per disaster also have a populated `cast23.blend` and `.survivors.json` manifest. The tornado gallery includes a separate [seed 26 observation](results/tornado-banks/suburban_seed26_S0075.jpg) beside the crushed car. Survivor IDs refer to one scene and cast seed. Use the candidate number to follow an alternative across draws from the same bank.

Run in this checkout's `citykit` directory with Blender on the executable path. The `--plan-only` form writes a small assignment file. Omitting it bakes the selected survivors into the frozen base and opens the result in Blender's background mode for verification. Add `--usd` to export a static stage. This step does not run evaluation.

```sh
python3 world.py --survivor-bank results/hurricane-banks/urban-03*max0.bank.json --survivor-seed 23 --plan-only
python3 world.py --survivor-bank results/tornado-banks/suburban-03*max0.bank.json --survivor-seed 42
python3 world.py --survivor-bank results/fire-banks/urban-03*max0.bank.json --survivor-seed 42 --survivor-count 50
```

To rebuild a reference bank with its original inputs, first assemble the unpopulated scene. Keep the pose cache in `results/quake-banks`. The builder validates the base and plan, freezes the source hashes and checks 100 draws. The optional `--bake-seed 23` also saves and checks one populated scene.

```sh
python3 world.py --assets results --out results/hurricane-banks --locality suburban --disaster hurricane --layout 3 --level 3 --seed 23 --survivors 0
blender -b --factory-startup --python-exit-code 1 -P quake_people.py -- build results/hurricane-banks/suburban-03*max0.blend --multiplier 10
python3 hazard_visibility.py
```

[Custom scenes](WORLD.md#custom-scenes) generate directly on the assembled geometry. Set `survivor_count` to `"auto"` or a specific nonnegative integer. A new `survivor_seed` changes people without changing the event or prior occupancy. Custom worlds have no persistent bank. Use `workload_scale` to scale automatic counts, and inspect the saved survivor manifest for actual counts and shortfalls.

## Placement and evidence

**Hurricane.** Surviving rooms, windows, exits and upper refuges are candidates. Flooded floor slabs cannot host ordinary room poses. [The federal Katrina review](https://georgewbush-whitehouse.archives.gov/reports/katrina-lessons-learned/text/chapter4.html) describes people stranded above inundated floors. [NHC's Harvey report, figure 19](https://www.nhc.noaa.gov/data/tcr/AL092017_Harvey.pdf#page=74) shows people in flooded streets. [AP's Harvey coverage](https://apimagesblog.com/blog/2017/8/28/catastrophic-floods-strike-houston) and [a local account of an air mattress rescue](https://abc13.com/post/13-year-old-rescues-neighbors-on-air-mattress-/2393284/) document improvised flotation. These sources support the types of locations. They do not provide a universal frequency for each pose.

Street candidates follow the damaged property's frontage and the local flood sheet. The final mesh supplies the waterline and road height. Seated poses start at 7.5 cm of water and standing guarded poses require at least 18 cm. Every contact patch must rest on an eligible submerged surface. The head and chest markers must clear the water by 14 cm and 3.5 cm respectively. Water occludes the silhouette during visibility testing. A face-up pose on an air mattress requires at least 40 cm at the center, 25 cm at each of 15 probes across the deck, and a nearly level local waterline. A mesh fitted to the pose supports the person with about 11 cm of deck above water. The sampler reserves space for both body and float. These thresholds are geometric choices for static scenes. There is no active buoyancy simulation, unsupported drifting pose or underwater target.

**Tornado.** The search favors remaining ground-floor rooms, doorways and windows, plus debris near its measured source. A wall failure rules out the missing top storey and a swept slab rules out indoor poses. [The Alabama tornado study, Table 3](https://pmc.ncbi.nlm.nih.gov/articles/PMC3867464/) recorded 43 first-floor, four upper-floor and nine basement cases among 56 injured respondents in permanent homes. The generator gives occupied residential first floors four times their usual floor weight. It does not invent basements.

**Fire.** The generator samples occupied floors that still exist, room interiors, windows, doors and exterior escape areas. Burned-out sites contribute only exterior candidates. Checks reject points close to active vents and in the incident heat field. The [Firefighter Rescue Survey, pages 10–11](https://www.firefighterrescuesurvey.com/uploads/2/5/3/6/25366566/_just_the_numbers__the_first_2000_.pdf#page=10) records 619, 390, 114 and 34 surviving rescues on floors one, two, three and higher, respectively. These relative frequencies guide proposals among eligible floors. Geometry, observation checks and sampling change the resulting proportions. No smoke transport or physiological survival model is implied.

**Vehicles.** The inventory distinguishes crushing, overturning, fire damage and flooding. A wind-damaged vehicle can supply an exterior door-side location only when it is crushed or overturned and tied to the damaging debris. The current cabin meshes lack usable seat geometry. No one is put through a solid cabin or in a burned-out vehicle. The report distinguishes these exterior candidates from occupants.

## Reading the report

The [counts CSV](results/hazard_placements.csv) gives counts by scene and pooled rows marked `all`. For flood positions it includes the minimum and maximum center depth in metres among the bank options. Empty depth cells mean that no placements qualified. The [distribution CSV](results/hazard_visibility.csv) uses `options` for every verified alternative, `seed23` for the example draw and `sampled` for the total across seeds 0–99. A frequently selected option contributes once to the first group and once per appearance to the last.

A location groups nearby pose alternatives within 1.65 m horizontally and less than 1.9 m vertically. Each location gets one draw ticket, regardless of its number of poses. Draws respect occupancy, sightlines, actor separation, location uniqueness and geometry conflicts. The search aims for ten locations per active survivor. Compact sites may run out of accessible space. The report distinguishes physical locations from all pose options, seed 23 from all sampled appearances, and requested from realized amounts.

Visibility means the fraction of the projected clothed silhouette visible from the recorded observation. It includes partial views through openings, and the separate through-glass category requires an optically clear pane. A clear pane alone does not establish entrapment. A ground witness requires a checked local approach. An aerial witness requires open space and a view above the water. These tests do not imply global robot reachability. The cited studies report rescue or injury locations, with no comparable camera-visible percentage distribution.
