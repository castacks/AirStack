# Urban earthquake • asset plan

## 1. Establish scale

Use a synthetic grid based on downtown Portland, Oregon. The project’s 10 August 2026 OSM survey measured 45.84 km of street centerlines in 1.96 km² and a near-square block pattern. A uniform infinite grid at this density would have a pitch of 2 / (45.84 / 1.96) km = 85.5 m. The [City of Portland plan, p. 126](https://www.portland.gov/sites/default/files/2020-02/downtown-community-residential-plan-1997.pdf#page=126) records 200 ft blocks, 60 ft rights of way and eight 50 × 100 ft lots per block. That gives 79.25 m center to center. Round the plat to 80 m, within 7% of the OSM estimate, with 60 m of land and 20 m of public right of way. Pair adjacent lots into four nominal 30 × 30 m sites. Use 12 m of asphalt and two 4 m sidewalks. Keep the 6 m rear of each site for a shared 12 m service court. Street-to-street crop with complete perimeter roadways is 172 × 172 m. Four blocks have 64–66.7% coverage depending on the frontage mix.

Source data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), ODbL. Project aggregate table in SEI-COA `disaster-dataset/scene_gen/tools/osm_measurements.md`, with sampling script `osm_street_stats.py`. The block subdivision logic follows the separate axis and carriageway idea from `layout/city_layout.py`. This is a new layout. No individual OSM features were imported. Footprints, heights, alley setbacks and building uses are design choices within these lots. The sample’s inventory of street furniture is incomplete.

## 2. Schedule each building

Rows within a block go southwest, southeast, northwest, northeast. Front doors face the nearest east-west street. Heights use 3.6 m per floor with 260 mm slabs.

| Block | Parcel | Type | Width (m) | Floors | Light | Moderate | Major |
|---|---|---|---:|---:|---|---|---|
| SW | Linden | Brick walk-up | 22 | 4 | Minor | Moderate | Severe |
| SW | Alder | Concrete clinic | 28 | 5 | Minor | Severe | Partial collapse |
| SW | Atlas | Classical library | 26 | 3 | Unaffected | Unaffected | Severe |
| SW | Pearl | Art Deco tower | 24 | 12 | Unaffected | Minor | Severe |
| SE | Ember | Corner bakery | 20 | 3 | Unaffected | Unaffected | Severe |
| SE | Axis | Converted brick mill | 26 | 3 | Minor | Moderate | Severe |
| SE | Meridian | Stepped glass tower | 28 | 18 | Unaffected | Minor | Severe |
| SE | Moss | Garden apartments | 22 | 5 | Unaffected | Unaffected | Severe |
| NW | Juniper | Conservatory | 20 | 3 | Minor | Minor | Severe |
| NW | Harbor | Balcony hotel | 26 | 7 | Unaffected | Moderate | Severe |
| NW | Northline | Ribbon office mid-rise | 24 | 9 | Unaffected | Unaffected | Severe |
| NW | Chapters | Reading hall | 28 | 4 | Unaffected | Minor | Severe |
| NE | Forma | Steel exoskeleton | 24 | 4 | Minor | Moderate | Severe |
| NE | Spruce | Brownstone row | 22 | 4 | Unaffected | Minor | Severe |
| NE | Rye | Sandstone row | 24 | 3 | Unaffected | Minor | Severe |
| NE | Willow | Outpatient pavilion | 26 | 2 | Unaffected | Unaffected | Severe |

The 89 storeys include two groups of three narrow homes. The footprint totals 9,360 m² before projections. Upper floor plates taper at the two taller towers.

## 3. Model the reusable kits

- Streets and service courts — road surface, lane markings, parking, crossing bars, curbs, jointed sidewalks, signals, unlettered sign panels, drains, lamps, bins, bicycle racks, benches, hydrants, tree grates, trunks and leaf clusters, vehicles, service containers and utility hardware.
- Envelope — floor plates with stair openings, columns, brick and stone courses, curtain walls, insulated panels, clear panes, mullions, sills, retail doors, shade canopies, cornices, projecting balconies, metal rails and lights.
- Service elevations and roofs — rear exits, window AC, fire escapes, utility runs, parapets, stair housings, air handlers, tanks, ducts, antennas and vents.
- Rooms — partitions, doors, return stairs, ceiling fixtures and light sources, counters, shelving, chairs, tables, desks, beds, casework, textiles, art, plants, supplies, utility spaces and program-specific equipment.
- Earthquake variants — wall loss, displaced frame members, failed openings, localized settlement, masonry and concrete fragments, bent reinforcement, displaced equipment and furnishings. Keep the lot and camera schedule fixed.

## 4. Check the result

Compare the full district, service court and intersection, then each building from multiple exterior and indoor positions. Check the cameras against geometry and remove temporary render files after assembling the review.

## 5. Generated inventory

Counts are constructor calls in each complete scene. A rack with a bicycle is counted as one assembly. A photovoltaic array may contain multiple panels.

| Group | Contents per district |
|---|---|
| Transport | 18 coupes, 27 wagons, 11 panel vans, 10 bicycle and rack sets |
| Intersections | 16 signal poles with blank direction panels and pedestrian heads, 32 street lamps, 8 hydrants |
| Pedestrians | 32 street trees in grates, 24 benches, 16 litter baskets |
| Service courts | 8 dumpsters, 8 pallet and carton sets, tied bags, doors, meters, cables, AC lines, drain grilles and bollards |
| Rear walls | 10 fire escapes, 59 AC condensers and 16 electrical service assemblies |
| Roofs | Three timber tanks, 16 stair enclosures, air handlers, chimneys, solar panels, antennas and screened plant |
| Circulation | 89 storeys, 16 roof exits, common stair passages and individual row house entries |
| Lights | 1,007 area lights intact, 834 in the major scenario and one sun in each scene |

The mapped street-tree inventory was sparse in Portland. The 32 trees are closer to the project’s Chicago count (1,222/km², about 36 in this crop). The Portland sample of 423 bike racks/km² suggests about 13 here. Other counts serve visual coverage in this small crop. Placement is deliberately denser around intersections, shops and service entries. Portland sample center 45.5202° N, 122.6742° W, 700 m half-width.

The four sites in each block cover 64–66.7% of its 3,600 m² plot area. The full district covers 9,360 m² of ground with buildings.
