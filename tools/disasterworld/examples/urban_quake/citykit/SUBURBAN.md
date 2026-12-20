# DisasterWorld | Suburban earthquake reference layouts

These are the original 1 km × 1 km Blender layouts. Each numeric ID selects a road network and set of parcels. Earthquake level can change independently.

## Opening the scenes

Each district file opens independently in Blender 4.5 LTS. Start with suburban-02 for the commercial corridor and attached homes, suburban-03 for woodland and larger lots or suburban-01 for the large park. Use Cycles to see material variation and glazing. Select a camera in Views, then use Ctrl + Numpad 0. The District camera covers the full site. Main street and Woodland edge show a smaller area. Cameras named for each land use show the same parcel in the intact and damaged files.

| Layout | Baseline | Earthquake | Total parcels | Detached | Duplex | Townhouse rows | Apartments | Business or civic |
| --- | --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| suburban-01 | suburban-01-intact.blend | suburban-01-light.blend | 389 | 270 | 54 | 34 | 18 | 13 |
| suburban-02 | suburban-02-intact.blend | suburban-02-moderate.blend | 416 | 245 | 75 | 56 | 21 | 19 |
| suburban-03 | suburban-03-intact.blend | suburban-03-major.blend | 392 | 322 | 35 | 15 | 9 | 11 |

Counts describe sites. A single terrace or apartment site contains multiple homes. Each square covers 1 km², with the origin at the centre, +Y north and +Z up. Use a district's own baseline to isolate damage. The table shows the default level of each layout.

## Reusable building designs

The suburban library contains 900 building designs. Each row in **designs.csv** identifies one design by category, seed, Blender file, collection and geometry fingerprint. Count the rows once regardless of placement or damage. The library includes 350 detached houses, 100 duplexes, 80 townhouse rows, 80 apartment buildings, 100 retail stores, 50 diners, 40 schools, 30 medical clinics, 40 workshops and 30 neighborhood service centers. Service centers combine workshop bays with a glazed customer reception area.

Keep **suburban-assets.blend** and all **pack-*.blend** files in the suburban directory. The first file preserves the A and B collection names from earlier plans. The other files hold the added designs. Each design is available intact and with local and major damage. A new plan shuffles the design pool for each parcel type and exhausts it before reusing a design. Existing saved plans retain their original assignments.

Use the following command to check the saved library and rebuild the index from a source checkout.

```sh
blender -b --factory-startup --python-exit-code 1 -P audit_buildings.py -- results/suburban
```

The suburban check compares the coordinates of upper building geometry on a centimetre grid. It excludes instanced props, material choices and ground-level details. The urban check uses facade geometry. Designs in a family share building components and can look similar.

Use the Asset Browser to add a collection, or append a collection into another file. Each origin is the centre of the street-facing edge. The building faces local −Y. The lot extends in +Y. Creating independent copies is necessary before editing one instance in isolation.

## Design and provenance

The street graph comes from the existing DisasterWorld project's MIT-licensed scene_gen/layout/suburb_net.py. A snapshot and its license are bundled for reproducibility. These are synthetic layouts. No individual address, parcel or street has been traced. The municipality's account of [Mt. Lebanon business districts](https://mtlebanon.org/businesses/business-districts/) informed the use of two different concentrations of shops and services. The [Seattle street furniture guide](https://seattle.gov/transportation/permits-and-services/permits/applicant-guides/ag-1084) informed the separation of the furniture strip from the walking path.

Suburb plan generation starts with curving collectors, local streets, turning bulbs and any reserved park. Two activity centres are selected on the collector network. A school and larger commercial parcels are placed first. Small apartment courts and attached housing cluster nearer the centres. The outer zones favour wider lots, more spacing, ranches and larger houses. A spatial index and separating-axis tests reject intersecting lot rectangles, park reservations and buffered street segments. Gaps receive woodland clusters. suburban-01 has a 140 × 140 m park, suburban-03 has 140 × 60 m sports grounds and suburban-02 has no reserved public park.

The three p*.json plans contain the road polylines, public park where present, tree clusters, activity centres and lot data. The district CSVs list the front midpoint x and y in metres, angle in radians counterclockwise from the local axes, width w, depth d, road edge, side, setback for detached homes and duplexes, design seed and earthquake grade. Grade 0 means intact, 1 means local damage and 2 means major damage. The intact file uses grade 0 throughout. The building seed is separate from the layout seed. Changing the latter also changes the address inventory.

## Change the earthquake level

Use `--district suburban-01`, `--district suburban-02` or `--district suburban-03` to select a layout. Omit this option to process all three. Use `--level 0` to build only the intact scene, `--level 1` for light, `--level 2` for moderate or `--level 3` for major. Levels 1 to 3 also build the intact scene. Use a separate output folder per comparison to retain each run’s plans and images.

For example, these commands generate the second layout at the highest level and check both saved files.

```sh
python3 suburbs.py plan --district suburban-02 --level 3 --out comparison
python3 suburbs.py build --district suburban-02 --out comparison
python3 suburbs.py verify --district suburban-02 --out comparison
```

The plan and build steps save the selected level in the matching p0.json, p1.json or p2.json file. Subsequent builds read this value. To reassign damage without regenerating the road network, pass another level to the build step. Level is a scene setting. The 0–2 grade stored on each parcel refers to that asset's condition.

## Rebuilding

Run the following from source/citykit, with Blender on PATH or set BLENDER to its absolute path. Use a new directory to preserve any scene edits.

```sh
python3 suburbs.py plan --out rebuilt
python3 suburbs.py build --out rebuilt
python3 suburbs.py library --out rebuilt
python3 suburbs.py verify --out rebuilt
python3 suburbs.py photos --out rebuilt
python3 suburb_maps.py rebuilt
```

The build step reads the saved plans and generates any missing ones. The all command runs all scene and photography steps. The map script requires ReportLab and the three JSON plans. Photos omit distant instances outside the area of interest. Aerial maps use the complete plan.

These are static scenes for Blender. Rooms seen through openings have furnishings, while deeper interiors vary in detail. Doors are fixed. The grade model has no physical calibration. Tests cover lot reservations, saved mesh validity and placement of parcel instances. They do not certify every small prop, branch, debris fragment or walking path for collision-free navigation. No USD export or simulator collision layer is included.
