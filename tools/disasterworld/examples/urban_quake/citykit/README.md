# DisasterWorld | Urban earthquake reference layouts

These are the original 1 km × 1 km Blender layouts. Each numeric ID selects a geography and asset inventory. Earthquake level can change independently.

## Open the districts

Extract the city ZIP as a folder. In Blender 4.5 LTS open a district file. Keep all twelve pack files beside the six district files. The district files use relative paths to those shared collections. Units are meters. +Z is up, +Y is north. The origin is at the center of each 1 km square. Use solid view with material colors to explore these large scenes. Use Cycles for transparent windows and lit interiors. Switch cameras in the Views collection. Turn overlays on to select the building empties. A block can be hidden as a collection.

| District | Intact baseline | Earthquake scene | Intact / local / major in earthquake | Parks |
| --- | --- | --- | --- | --- |
| urban-01 | urban-01-intact.blend | urban-01-light.blend | 372 / 144 / 12 | 11 covering 27,255 m² |
| urban-02 | urban-02-intact.blend | urban-02-moderate.blend | 180 / 220 / 128 | 0 plus a public waterfront |
| urban-03 | urban-03-intact.blend | urban-03-major.blend | 0 / 0 / 528 | 6 covering 52,000 m² |

The table lists the default level of each layout. To isolate the effect of damage, compare each damaged district with its own intact counterpart. The damage grades and spatial distributions are authored scenarios. They carry no seismic intensity or fragility calibration.

## Street furniture

The current curb layer adds bike racks, mail drops, meters, EV chargers, seating, paired waste bins, drinking fountains, lockers, bollards, controller cabinets and crossing signs. Commercial, residential, civic and industrial frontages use different mixes. Temporary barriers and cones appear only in the earthquake files.

Refer to SUBURBAN.md in source/citykit for the separate suburban reference build.

## Find a building

Add the extracted folder to Blender's Asset Libraries in Preferences under File Paths. Search the Asset Browser by code, use, roof or style. The two marked collections per ID represent the intact and major states. To use the third state, choose File > Append, enter the pack's Collection folder, and select a building by ID and the suffix local. Each pack opens to a grid of 100 intact buildings. Entries are collection instances with nested reusable parts. Editing a shared component may affect multiple buildings. Make a copy before editing.

* **buildings.csv** lists all 1,200 IDs, their source packs, dimensions, use and district memberships. The front faces local −Y. The anchor is 7 m behind the facade. The main footprint extends from −7 to +17 m in local Y. Floor spacing is 3.6 m. Roof equipment may extend above the roof slab.
* **urban-01.csv**, **urban-02.csv** and **urban-03.csv** list the actual anchor positions and yaw in degrees about Z. Block A01 is southwest. The damage column applies to the earthquake file only. The baseline always uses intact.
* **parks.csv** lists centers, local dimensions, area and yaw. The numbers cover park land and exclude surrounding sidewalks. Plazas and waterfronts are counted separately from parks.
* In the catalog, B0001–B0100 are in pack00.blend and B1101–B1200 are in pack11.blend. The number followed by F is the floor count. Each comparison uses the same scale within a pair.

## Design and limitations

The 12 × 12 grid uses an 80 m pitch. Four sites per block would accommodate 576 buildings before reserving public space. Each layout retains 528 buildings. Each has 272 exclusive IDs and shares 128 with each other district. None occur in all three. Buildings are generated from 32 use and facade families. Reused elements include room layouts, stairs, windows, roof plant and street furniture. The geometry varies by width, bays, fenestration, height, stepbacks, roof and detailing. There is no applied branding, signage or lettering on the buildings.

urban-01 combines a civic core, plazas, a pedestrian promenade and infill parks. urban-02 interrupts the grid with a continuous waterway, quays, five bridges and commercial frontage. urban-03 offsets two grids along a boulevard and combines a four-block park with sports grounds, pond walks and smaller neighborhood parks. The reference layouts use seed 23. Set the DISTRICT_SEED environment variable to another integer before generating and verifying a new run. The generator then varies park programs, locations and block sizes in urban-01 and urban-03 without changing the building count. urban-01 retains its six infill sites. urban-02 retains its waterfront and has no dedicated parks. The same seed controls building assignment and the clustered exposure field. The reference park photographs illustrate the available designs regardless of seed.

Local damage adds exterior spalling and displaced ground-floor contents. Major variants remove selected facade bays, expose rooms, damage roof or street elements, and displace interior contents. A major grade can mean concentrated structural loss on one side. Other faces and some upper floors can remain standing. The geometry is static. No structural dynamics, navigation meshes, collision proxies or Isaac Sim export are included. Footprint checks address principal walls and park bounds only. Small props, debris and overhangs have not been exhaustively collision-tested.

### Street and building detail

Use Cycles to see the angle-dependent glass reflections, wood grain, tile joints, masonry staining and repair seams. Solid mode omits these shader details. The materials are generated in Blender and require no external texture folder. The buildings and room furnishings have no lettering or logos.

The same district seed keeps the road repair pattern fixed between baseline and earthquake scenes. Each 68 m street segment draws from 16 surface patterns. A damaged segment adds one of three levels of local uplift. The mesh carries the lane paint and repairs over the crest, then returns to street level before the parking lanes. The probability of uplift per eligible segment is 4.1% at level 1, 17% at level 2 and 36% at level 3. All baseline segments are flat. These are visual scenario settings.

The photos step includes the urban-01 bus stop, the urban-02 dock and urban-03 close-ups of pavement, vehicles and a loading alley for layout seed 23. To test all road patterns and the vehicle meshes without building a city, run `blender -b --factory-startup --python-exit-code 1 -P verify_world.py` from the citykit directory.

### Reproducing building damage

The included damaged assets use seed 0. The damage seed controls the variation within each building's assigned failure type. It preserves the plan, intact model, affected side, failure category and set of affected floors. Change DISTRICT_SEED separately to change the urban layout.

Each building has a connected run of failed bays per affected story. Its reach varies around a shared footprint. Streams keyed by building ID, floor, part and bay isolate the choices for glazing, awnings, broken edges, room contents and rubble. The generator shares furniture modules to keep large scenes manageable. A separate debris layer varies across floors, and rooms with torn slabs use custom geometry. Corner failures can break through the floor or roof on brick walk-ups, bay-window flats, schools, cafés, bakeries, bookshops, corner markets and boutique inns. Deeper damage is restricted to areas where the adjacent walls have both failed. Other styles use their own facade, glazing and debris details.

To compare the same café under another damage seed, build pack 05 in a fresh folder. The major step adds both local and major variants to the intact file. Always start with the intact step when changing a seed. Keep the original pack in its original folder for comparison.

```sh
python3 generate.py intact --batch 5 --out results/seed42
python3 generate.py major --batch 5 --damage-seed 42 --out results/seed42
python3 generate.py previews --batch 5 --out results/seed42
```

In the Blender Asset Browser, search for B0549. To see the new variant in the district, copy the other eleven packs beside the new pack05.blend. Rebuild the district with `python3 generate.py cities --city urban-03 --level 3 --out results/seed42` so that nearby props respond to the new damage geometry. The location is block D07. The fracture_seed property on each damaged building collection records its seed. The full build also accepts --damage-seed or the URBAN_DAMAGE_SEED environment variable. Run `python3 -m unittest test_variation` to check the seeded streams and bay limits.

## Change the earthquake level

Choose a layout with `--city urban-01`, `--city urban-02` or `--city urban-03`. Choose the level with `--level 0` for an intact baseline only, `--level 1` for light, `--level 2` for moderate or `--level 3` for major. The last three options also build the baseline. Omit the city option to apply the level to all three layouts. In a fresh output directory the default levels are 1, 2 and 3 respectively. The plan and city steps record the selected values in urban-levels.json. Future steps reuse these levels unless overridden.

For example, place the twelve pack files together in a new folder called comparison. Then run these commands to build layout 01 at level 3 without regenerating its buildings.

```sh
python3 generate.py cities --city urban-01 --level 3 --out comparison
python3 generate.py verify --city urban-01 --out comparison
CITY_DIR=comparison python3 guide.py maps
```

The resulting pair is urban-01-intact.blend and urban-01-major.blend. Keep separate output folders for comparisons that need their own CSVs and photographs. The maps step uses all three layout plans, even if you only built one Blender district.

## Rebuild

Run from the citykit source directory with Blender 4.5 on PATH, or pass --blender with the executable path. Use a fresh output directory to preserve edited files.

```sh
python3 generate.py plan --out results
python3 generate.py all --out results
python3 guide.py
```

The plan step is an optional dry run. The full command generates intact packs first, adds major and local damage, builds thumbnails, assembles the streets and parks, and reopens all files for checks before rendering. Separate steps are intact, major, metadata, previews, cities, verify and photos. Pass --batch 0 through --batch 11 to generate a single pack during the building steps. Use --standalone on both cities and verify to embed the buildings instead of linking the packs. This can take considerably longer. The optional PDF script requires ReportLab and Pillow. Set CITY_DIR for guide.py if using a nondefault output path.

The district plans are calculated from the placement records. Asset studies are staged with neighboring models for context. The neighborhood views use the district files directly and omit distant objects outside the shot.

## References

The 80 m block pitch follows the earlier Portland scale study in ASSETS.md. Aggregate street measurements © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), ODbL. No individual OSM features or third-party park meshes were imported.

* [Greenacre Park, New York](https://greenacrepark.org/design/) informed the small planted courtyard and water wall.
* [South Park Blocks, Portland](https://www.portland.gov/parks/south-park-blocks) informed the linear pedestrian spine and repeated canopy.
* [Cal Anderson Park, Seattle](https://www.seattle.gov/parks/parks/cal-anderson-park) informed the mix of play, water, open lawns and sports.
* [Boston Public Garden landscape study](https://budget.boston.gov/sites/default/files/embed/b/boston-public-garden-study-report.pdf#page=7) informed the asymmetric shoreline, walking circuits and bridge at the narrow crossing.
* [Bryant Park, New York](https://bryantpark.org/the-park/horticulture) informed the open lawn and lines of tall shade trees.
* [Tanner Springs Park, Portland](https://www.portland.gov/parks/tanner-springs-park) informed the wetland, bank planting and boardwalk.

## Park views

Open parks.blend on its own to browse the 17 intact park collections. The parks step in generate.py builds this file. Running photos first supplies thumbnails. The guide script can also build parks.pdf from the reference renders.

The reference district park in urban-03 is 140 × 140 m. Use the Lake crossing and Common lawn cameras for ground-level views. The Wetland walk camera visits the separate park in the northeast. In urban-01, the 60 × 140 m promenade has parallel canopy walks, a lawn and paved gathering areas. urban-03 uses a winding greenway for the same parcel size. The ten shared tree models use green foliage. Each model has a seeded branching pattern, tapered wood and folded leaves. Seasonal flowers are limited to the lower planting beds.

Use Cycles to see bark grain, leaf translucency, granular play surfaces and water ripples. Solid view shows the base material colors. Trees, reeds and shrubs use shared mesh collections. Keep collection instances when possible, as realizing every leaf across a district can use substantial memory. The bark, foliage and ground materials are generated in botany.py and need no external textures. Shader detail may need baking for other renderers.

The park programs are in park_design.py. Paths are interpolated through specified entrances and destinations. Tree placement uses a seeded spacing check against route segments, shore samples, furniture reserves and other trunks. Larger canopies can overhang paths. Water surfaces, vegetation and the minor terrain transitions are visual geometry. The park terrain is predominantly level.
