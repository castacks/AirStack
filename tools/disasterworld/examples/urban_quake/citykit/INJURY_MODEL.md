# Historical injury sampler

The current generator, workload export and bank builder do not use the model on this page. See [scene generation](WORLD.md#people-in-the-generated-scene) for active count controls and [storm and fire survivors](HAZARD_SURVIVORS.md) for location rules. This page documents earlier experiments only.

## Denominators and defaults

Each site contributes its own estimated occupancy. A detached house counts as one household, a duplex as two, a terrace as one per unit, and a suburban apartment block as one per unit per floor. The model uses [US Census QuickFacts, 2020–24](https://www.census.gov/quickfacts/fact/table/US/IPE120219) at 2.53 persons per household, multiplied by 841/1,201 during the day.

Other sites use footprint area times floor count, with separate uses for ground and upper floors. [FEMA Hazus Inventory 6.1, Table 5-32](https://www.fema.gov/sites/default/files/documents/fema_hazus-inventory-technical-manual-6.1.pdf#page=109) supplies peak day and night floor areas per occupant. These defaults were developed for tsunami scenarios in US territories excluding Puerto Rico. Transferring them to these scenes, treating lobbies as circulation space, and assuming occupied homes are modeling choices. For local calibration, set a site's `occupants` to an integer or a mapping such as `{"day": 12, "night": 4}`. Counts from fractional loads use seeded stochastic rounding.

| Event | Reference rate | How the scene uses it |
|---|---|---|
| Earthquake | [NIBS Appendix E, Table E-1](https://nibs.org/wp-content/uploads/2025/04/hms_vol2_app.pdf#page=63) indoor severities 1–3, excluding deaths | Local damage uses 0.05% below a response of 0.5 and 0.28% otherwise. A wall contact alone uses 0.05%. Major uses 1.101%, explicit complete damage 6.01% and collapse 65%. The visual grade mapping is approximate. |
| Tornado | [Fricker, 2020, Tables 2–3](https://www.ulm.edu/employee/tfricker/pdf/13.pdf#page=3) reported 24,229 injuries among 1,129,460 estimated residents in **casualty-producing** US tornado paths | Transfer to exposed occupants only. Assumed multipliers are 0.30 for incidental exposure, 0.65 local, 1.22 major and 1.70 for a known swept slab. These factors do not represent measured EF classes. |
| Hurricane | [CDC Sandy survey, Table 2](https://www.cdc.gov/mmwR/pdf/wk/mm6342.pdf#page=13) first-week injuries among non-evacuees in inundation zones, including cleanup | Use 23/771 for exposed dry interiors, 28/243 for shallow water and 24/95 at or above 0.9144 m. Finished-floor depth approximates home flooding. The original shallow group also included nonliving spaces. The scenario assumes an immediate fraction of 0.20 via `acute` and transfers household rates to commercial sites. |
| Fire | USFA 2017–19 nonconfined fires, Table 2 in the [residential](https://www.usfa.fema.gov/downloads/pdf/statistics/v21i2.pdf#page=2) and [nonresidential](https://www.usfa.fema.gov/downloads/pdf/statistics/v21i9.pdf#page=3) reports | Assume one incident per affected occupied building, with 45.5 or 16.9 injuries per 1,000 incidents respectively. Hotels count as residential and shops with flats count as retail. |

Fire groups follow [USFA civilian injuries, p. 2](https://www.usfa.fema.gov/downloads/pdf/statistics/v21i4.pdf#page=2). The 82%, 12% and 6% groups correspond to one, two and three or more injuries. We approximate the last group as four and reuse those residential proportions for commercial fires. Group sizes cannot exceed occupants. The probability of an injury-producing incident equals the scaled rate divided by the resulting mean group size, capped at one. Other hazards draw independently per occupant.

## Hurricane exposure by floor

The Sandy survey measured household exposure. Applying its deep-water rate to everyone above a flooded lobby would exaggerate injuries in towers. We approximate an occupant's exposure using the water depth above their own floor. This transfer does not account for evacuation routes, outages or individual movements during the storm.

The planner subtracts the elevation of each floor from the water depth above the first finished floor. This depth already accounts for the building sill and terrain. Floor spacing is 3.60 m for urban buildings, 2.99 m for detached houses and duplexes, 3.10 m for suburban terraces and flats, and the asset's storey height for suburban commercial and civic sites. Each site records the ground-floor condition in `state` and the occupancy-weighted mean rate in `base_rate`. The planner applies `scale` and caps probabilities at one on each floor before averaging. A wet entrance can therefore affect where survivors are found even when the occupied rooms stay dry.

For example, with 1 m of water in an empty office lobby and all workers upstairs, the default immediate risk is about 0.60% per worker. Workers on a floor with 1 m of water would use 5.05%. Run `python3 -m unittest test_injury_model` from `citykit` to check the empty-lobby example, the 0.9144 m threshold upstairs, mixed uses by time of day, and cases where no dry story remains. These tests validate the implementation. The exposure assumptions still need local calibration.

## Earthquake collapse and partial views

A total loss still contributes injured survivors. The ordinary injury draw uses the nonfatal categories only. [FEMA Hazus, Table 7.1 and the accompanying discussion](https://www.fema.gov/sites/default/files/2020-09/fema_hazus_advanced-engineering-building-module_user-manual.pdf#page=78) distinguishes casualties who need rescue from immediate deaths and warns that a single building can differ greatly from regional estimates. Applying another survival factor to the already nonfatal group would count mortality twice.

The [USFA Field Operations Guide, p. 16-28](https://www.usfa.fema.gov/downloads/pdf/publications/field_operations_guide.pdf#page=234) includes surface debris, openings and selected voids in a primary search. It gives no probability of seeing a limb from a camera. The planner approximates the part of the collapsed footprint that could expose an injured person near the street. The following dimensions are scenario assumptions.

1. Given the sampled nonfatal injuries, draw each case at a uniform depth in the occupied footprint. Keep cases within one approximate body length (1.8 m) of the front. The eligibility probability before shared openings is `min(1, 1.8 / depth_m)`. The house plan excludes the garage and yard.
2. Split the front into bays about 5 m wide. The urban bay centers match the urban collapse debris fans. Seed each case's bay assignment independently and choose one candidate at random when several share a bay. An empty bay stays empty.
3. Append the selected cases as `rubble_void` with a lying pose. Each `frontage` value is a fraction from left to right as viewed from the street, `(bay_index + 0.5) / bay_count`. A value of 0.125 on a 20 m front represents 2.5 m from its left edge. The floor code 0 refers to the debris search area. It does not place a person on a lost storey.

This screen omits deeply buried cases, rear and side openings and people who may have moved away. A proposal can still fail when Blender checks the actual geometry. Neither a sampled injury nor an eligible position proves a survivor is visible. The number of visible targets describes the scene's camera search task.

Without a cap, the earlier ordinary candidates keep their original order and pose seeds. With a cap, all proposals compete by seeded priority before the two groups are ordered. For daytime, layout 3, level 3 earthquake, seed 23, 1 km square, the uncapped urban plan retains its 300 ordinary proposals and adds 143 rubble candidates. The suburban plan retains 15 and adds 6. These are pre-geometry counts.

### Reopened Blender scenes

These two example runs used rolling terrain, scene and population seed 23, the 128-adult MakeHuman cast, available NVIDIA furnishings and the settings above. Each target appears in exactly one observation category. The counts describe the generated scenes and can change with the asset library, seed or observation rules.

| Locality | Buildings | Estimated present | Sampled injuries | Direct | Partly under rubble | Through clear glass | Total targets |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Urban | 548 | 48,823 | 4,403 | 58 | 60 | 107 | 225 |
| Suburban | 392 | 2,072 | 53 | 4 | 2 | 2 | 8 |

The urban run sampled 4,103 injuries in 53 collapsed buildings. Of 143 cases near the front, 76 had no qualifying fragment, six lacked support and one failed collision checks. The remaining 60 had a verified partial observation across 38 sites. In the suburban run, two of six frontage cases had no fragment and two lacked support. The other two were visible at separate homes.

The checker recasts the saved lines of sight after reopening the Blender file. A geometric sightline leaves lighting, reflection, camera resolution and detection performance untested. When a sensor cannot observe through glass, filtering out `visibility=through_glass` leaves 118 urban targets and six suburban targets. See [WORLD.md](WORLD.md#people-in-the-generated-scene) for the observation rules and verification command.

## Where to search

The [Firefighter Rescue Survey, pp. 10–11](https://www.firefighterrescuesurvey.com/uploads/2/5/3/6/25366566/_just_the_numbers__the_first_2000_.pdf#page=10) recorded surviving rescues in a voluntary sample. The model uses 121 near exterior doors, 72 below windows and 423 elsewhere on the floor as relative indoor weights. Occupied stories use weights of 619, 390, 114 and 34 for the first, second, third and higher stories combined. Entrance candidates stay on floor one. The 64 balcony, porch and deck survivors among 1,183 room-coded survivors approximate an outdoor exit share.

Other location weights are scenario assumptions informed by [Loma Prieta injury patterns](https://www.nationalacademies.org/read/2269/chapter/6), [Alabama tornado interviews](https://pmc.ncbi.nlm.nih.gov/articles/PMC3867464/) and [Katrina rescues](https://www.hsgac.senate.gov/wp-content/uploads/imo/media/doc/Katrina/FullReport.pdf#page=15). Injury locations and rescue locations can differ. Standing quake sites favor interiors (90%) and tornado sites favor interiors (80%). Flooded sites favor upper refuge (60%) or a dry exit (40%). Refuge draws sample dry upper floors in proportion to their occupancy. Poses are illustrative.

The planner excludes collapse cases that miss the frontage screen, missing upper refuges and indoor draws at burned-out or swept sites. It never moves a rejected case to another site. `scale` multiplies injury rates only and `limit` caps a seeded selection. Zero cases is valid. At plan time, `injured = excluded + capped + proposed`. Blender can reject additional candidates after checking the finished geometry.
