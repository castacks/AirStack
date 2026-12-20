# Earthquake survivor placement

Open [the offline survivor map](results/quake-banks/earthquake_survivors.html) to compare all six 1 km² earthquake scenes. Select **Next seed** to change the people while holding the environment fixed. Select **View Blender renders** to see the least visible examples first. Open any image to enlarge it and select **Show on map** for its location. Seeds 0–99 are precomputed for the map. The command line accepts other integer seeds. The [placement audit](results/quake-banks/earthquake_placement_audit.csv) lists bank sizes and sampled counts. A location means one physical placement, even when several poses are available.

| Scene | Active survivors | Distinct locations | Locations changed from seed 23 to 24 |
| --- | ---: | ---: | ---: |
| Suburban 1 | 50 | 500 | 37 |
| Suburban 2 | 100 | 1,000 | 81 |
| Suburban 3 | 200 | 2,001 | 153 |
| Urban 1 | 110 | 1,100 | 103 |
| Urban 2 | 219 | 2,310 | 182 |
| Urban 3 | 438 | 4,380 | 367 |

All 600 selections reached their target counts. For level 3, the two saved Blender scenes also passed mesh and visibility checks on reopening with seed 23. The example renders use local crops at the measured viewpoints. Dark interiors can make a geometrically visible body hard to recognize. See `quake_preview.py` for render settings.

## Partially visible survivors

In the revised level 3 draw at seed 23, 8 urban and 2 suburban survivors show less than 10% of their projected silhouette. The under-20% group includes those ten plus another 14 urban and 9 suburban survivors. The filters use the recorded observation point. From another direction a survivor may be easier to see or completely hidden. The limb label identifies one connected visible patch. A hand may be visible alongside part of the head.

The rubble-surface rule rejects positions with more than 80% of the body visible from the measured view. This is a visual design threshold for exposed decks. It does not apply to people beside a pile. Updating the urban level 3 bank kept 4,344 locations and replaced 36, with four additional open pose variants removed. Regenerate earlier urban level 3 draws against the revised bank before comparing IDs.

Clothing, hair, shoes and skin near debris collect seeded mineral dust and darker contact marks. Each placed person gets separate material overrides, preserving shared meshes and the original clean materials. Blender uses spatial variations in dust, surface orientation and contact height. The USD Preview Surface uses a mean tint and offset over the base texture. This approximation preserves the original texture detail and omits the small-scale Blender dust pattern.

The [visibility report](results/quake-banks/earthquake_visibility.html) compares the six banks with staged drone footage and includes separate earthquake field observations. Select all pose options, give each location equal weight or count sampled assignments across 100 seeds per scene. The chart uses upper-inclusive 10% intervals. The [CSV](results/quake-banks/earthquake_visibility.csv) keeps the original audit thresholds, including a separate fully visible group. Run `python3 quake_visibility.py` to refresh both.

## What the benchmark samples

Reserve placement banks for the 24 fixed benchmark scenes. The earthquake workflow covers six of them. [Custom worlds](WORLD.md#custom-scenes) place people directly in Blender. For each reference earthquake, generate the damaged city once and build a placement bank against the exact frozen geometry. A survivor seed chooses one observable group of living, injured adults. No healthy pedestrians, deceased people or fully hidden casualties appear in the search labels. A clear window is an optical path. It gives no evidence of physical access, mobility or entrapment.

The earlier Isaac Sim urban review had 156 individual examples, 130 showing at least 80% of the projected body and 47 using idle poses. All five examples in the 10–20% visibility band allowed intentional placement below terrain. See the [archived exposure distribution](../../../../final_disaster_dataset/_refresh_20261203/Earthquake/Urban/level_1/source_metadata/people_approvals/people_buried_varied_20261210_v3_exposure_distribution.json). The legacy Blender sampler also screened out everyone beyond one 1.8 m strip of a collapsed frontage. In the suburban level 3 example it sampled 53 nonfatal injuries, proposed 21 positions and verified eight. The bank searches independently of that one draw.

## Size the search task before building the bank

The [24-scene workload table](survivor_demand.csv) uses the fixed 1 km squares, rolling terrain, world and terrain seed 23, daytime occupancy, and layout equal to level. Each level therefore changes both layout and exposure.

The earthquake search counts are 50, 100 and 200 suburban survivors and 110, 219 and 438 urban survivors at levels 1 through 3. They define the search task. The six existing earthquake banks keep their frozen geometry and sampling weights for replay. New builds select sites using damage severity and occupancy. The storm and fire [calibration](HAZARD_SURVIVORS.md) references the two level 3 counts without importing historical casualty estimates. Empty or unaffected worlds have zero automatic targets.

## Evidence and how it affects placement

| Observation | Generator decision | Limit |
| --- | --- | --- |
| [New Zealand earthquake injury claims, 2010–14, scene-of-injury table](https://mro.massey.ac.nz/server/api/core/bitstreams/491cbc82-2a53-43ea-9209-4683bcf33aef/content#page=6) list 10,076 home, 2,229 commercial, 358 industrial, 235 school, 64 medical and 1,012 road or street cases. | For standing sites with both kinds of location, use exterior debris weight 1,012 / 12,962 relative to occupied floors. Use each building's own occupants, uses, damage and actual available floors. | The subset excludes other categories. An injury location may differ from the point of rescue. A suburban street and a downtown tower need different exposure models. |
| [Santa Cruz study summarized by the National Academies](https://www.nationalacademies.org/read/2269/chapter/6) reported 3.3 times the injury risk for those inside when shaking began. | Include rooms, open entrances, upper stories and breached interiors with fallen material. Limit outdoor injuries around standing structures to sites with known debris sources. | A relative risk alone gives no percentage of survivors outdoors. |
| [Celikmen et al., Table 2](https://doi.org/10.1186/s12873-025-01174-3) report 104 physically entrapped among 160 injured people rescued from rubble. They record 56 curled, 30 side-lying, 27 prone and 5 supine. Curled positions varied from 27/42 in Maraş to 29/118 in Marmara. | Use side-curled, face-down, reaching and face-up poses around rubble. Include guarded and seated poses at standing properties. | Published posture rows including unknown sum to 129. The rescue sample cannot define a universal pose distribution, mortality rate or fraction visible. |
| [Fairfax Haiti extrications, Table 1](https://insarag.org/wp-content/uploads/2018/12/Annex_E_Survival_Interval_in_Earthquake_Entrapments_-_Published.pdf#page=4) include people pinned by an arm or legs and others who were unpinned. [Christchurch CTV accounts](https://www.dpmc.govt.nz/publications/special-honours-list-23-june-2014-bravery-awards) describe two women rescued from the compressed fourth floor. | Search different sides, rubble surfaces, edges, covered positions and openings. Record support elevation separately. Use an unknown source floor for collapsed and exterior cases. | Some live rescues involved tunneling or voice contact only. These cases cannot be visual search targets unless a real exposed patch exists. |
| [USFA field guide, 16-28](https://www.usfa.fema.gov/downloads/pdf/publications/field_operations_guide.pdf#page=234) includes surface debris and selected voids in a primary search. | Include partially exposed extremities. Keep access method, exposure, window transmission and visual embedding as separate fields. | A valid camera position is a local geometric witness. No route from a specific robot spawn is implied. |


## A 10× location bank

For two independent, uniformly random selections of K locations from N, the expected fraction reused is K/N. At 3× this is one third, at 5× one fifth, and at 10× one tenth. **Target 10×, flag anything below 3×.** Reuse can be higher because injury load, exposure, limited occupants and conflicting views restrict selection. Measure actual overlap across 100 seeds. Candidate generation attempts up to six passes, with at most two surveys of each collapse. A world with too little usable geometry can fall short. Neither the 3× check nor the target creates extra occupants.

1. Generate the terrain, buildings, furniture and earthquake once. Freeze a separate MakeHuman library with the exact clothed meshes, landmarks and contact patches for each pose seed. The supplied cache contains 140 frozen pose and character combinations from 128 adults. It can be rebuilt at a different size.
2. Inspect affected, occupied hosts independently of any one injury draw. For attached units, look at the loss matrix on the specific floor. Test standing rooms, doors, windows and the surviving deck behind a real broken bay. Label interior rubble only after finding two matching loose pieces nearby. Search the exterior around known debris sources. Probe all four sides of a collapse, overhead panels, edges, upper surfaces and partially embedded positions.
3. Check support and full-body collisions. In visual embedding mode, allow intersections with loose rubble from the assigned collapse. Confirm overlap, sample support on the pile and reject intersection with other geometry. Retain a complete body. No synthetic cover or lowering below terrain. Save the visual exception as `embedded`. Exclude these candidates for a strict geometry run.
4. Require a valid outdoor ground or aerial observation, or a checked walk through an open entrance. A witness through a single clear pane qualifies separately. A partial witness needs five connected sight samples at a real clothed body patch and an occluded head or chest. Measure the exposed share of the projected body using the same camera with and without the environment, with a 64 × 64 grid for patches and 40 × 40 otherwise. Reject under 5% visible and disconnected specks. The bands are below 20%, 20–40%, 40–80% and at least 80%. These thresholds are quality settings. A direct witness can still have hidden legs.
5. Merge placement origins closer than 1.65 m horizontally and 1.9 m vertically into one location. A pose, yaw, actor, camera or visibility change alone cannot increase the location count. Count different stories and different physical support points separately. Allow only one variant at a location in any draw.
6. Normalize sampling weight by property and by occupied floor. Within a floor, emphasize breached rooms and partial views. Downweight glass-only locations. Divide each remaining selection rate at a property by 1 + 0.45 times the number already selected there to limit crowding. These relative weights in `survivors/bank.py` are tunable design assumptions. Precompute pairwise exclusions for overlapping bodies, blocked observations and blocked approaches. Avoid repeated identities within 25 m or the same building. The injury workload, site occupancies, world, camera certificates and location bank remain fixed between draws.
7. Audit 100 configurations and replay seed 23. Verify the active meshes, support, occlusion and observer paths after saving and reopening a baked scene. Geometric masks do not test lighting, human recognizability or a detection network. No evaluation code runs during scene creation.

## Run from the citykit source checkout

Run the first three commands only for a new bank. The supplied banks already have their static environments and shared pose library. Changing the pose library invalidates existing banks, so use a fresh folder for a different cast. The recipe below uses a separate example directory.

```bash
export BLENDER=blender
folder=runs/earthquake-banks
"$BLENDER" -b --factory-startup --python-exit-code 1 -P quake_people.py -- poses "$folder" --people results/people
python3 world.py --locality suburban --disaster earthquake --layout 3 --level 3 --seed 23 --survivors 0 --out "$folder"
"$BLENDER" -b --factory-startup --python-exit-code 1 -P quake_people.py -- build "$folder"/suburban-03*max0.blend --multiplier 10
```

For the supplied maps, select a saved bank. The first command using it only writes a compact draw manifest. The next creates and checks a populated Blender scene. The seed in the bank command controls people independently of terrain, building choices, damage, pose cache and catalog construction. The bank fixes the environment, output directory and occupancy period. Use the existing USD exporter after baking or add `--usd` to the baking command.

```bash
banks=results/quake-banks
bank=$(find "$banks" -name 'suburban-03*max0.bank.json' -print -quit)
python3 world.py --survivor-bank "$bank" --survivor-seed 41 --plan-only
python3 world.py --survivor-bank "$bank" --survivor-seed 41
python3 world.py --survivor-bank "$bank" --survivor-seed 42 --no-glass --no-embedding --plan-only
python3 quake_people.py audit "$bank"
python3 audit_quake_banks.py "$banks"
python3 quake_map.py "$banks"
```

To include images when regenerating the map, pass `--frames` to `quake_map.py` with a directory containing the desired `quake_preview.py` JPEGs. The generator matches their names to saved casts. Running without this option produces a map without images.

Create the base scene in its final folder. Blender resolves relative texture paths from the scene file. To relocate a base scene, use Blender Save As with relative path remapping and then rebuild its bank. The bank checks the exact base file before baking. The supplied map is self-contained and can be copied independently.

The `--survivors` option caps the bank draw. To test a custom workload directly, use `python3 quake_people.py draw "$bank" --count 150 --survivor-seed 41`. The output reports the requested, placed and missing counts. The bank file stores location IDs, variant IDs, actor references, transforms, exclusions and observations. The separate `.survivors.json` in a baked run contains only the selected people. Keep the bank, its base scene and plan, and both pose-cache files together. Keep the private manifests out of policy inputs. This workflow uses static geometry and requires no runtime simulation of debris.
