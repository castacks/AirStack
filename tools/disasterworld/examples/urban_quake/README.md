# DisasterWorld | Urban earthquake

This Blender pilot covers four city blocks. The optional `--review` step generates **results/review.pdf** with 240 bookmarked Cycles views. **results/buildings.pdf** places each major-quake façade beside two interior views, four buildings per page. **results/library.jpg** and **results/alleys.jpg** pair the intact and damaged views. **results/fractures.jpg** shows the major damage up close. **results/comparison.jpg** gives a quick look at the ground failure, masonry loss and clinic collapse. The same step generates **results/review.html**, a smaller offline gallery with embedded thumbnails and ordinary anchor links. It needs no server, JavaScript, remote fonts or companion image folder.

## Optional review in order

1. **Pages 1–3** show the same district in four conditions and list the grade assigned to each building. The district has a footprint of 172 × 172 m. See [ASSETS.md](ASSETS.md) for the scale calculation, site schedule and reusable asset inventory.
2. **Pages 4–9** follow the central crossing and southern approach. On page 5, the percentages come from 14,400 downward rays in a 12 × 12 m square. They count samples where the roadway mesh differs in elevation by more than 10 cm from the original road datum. The check includes exposed fill and loose pavement. Vehicles, buried utilities and street furniture are excluded. This is a geometry comparison, with no passability threshold implied.
3. **Pages 10–13** show dumpster bays, pallets, damaged fire escapes, service entrances, meters and overhead cables. **Pages 14–16** compare the courts, a brick corner, roof equipment, a service staircase and the skyline.
4. **Pages 17–52** cover the southwest, southeast, northwest and northeast blocks in that order. Each building has an exterior view at all four stages, then paired roof and interior views for intact and major conditions. The 58 exterior and district cameras remain fixed. The 32 interior cameras move with their rooms.
5. **Page 53** looks down both library aisles before and after the quake. **Page 54** compares the taller towers at the damaged floors. **Page 55** shows four close-ups of timber joists, reinforcement, the braced glass façade and the road break. These extra viewpoints are made in memory by **inspect_closeups.py** and **inspect_damage.py**. The saved scenes retain their original cameras.
6. **Page 56** links photographs and explains how they influenced the shapes.

| File | Sites changed | Highest local grade |
|---|---:|---|
| intact.blend | 0 | Unaffected |
| light.blend | 5 | Minor |
| moderate.blend | 11 | Severe |
| quake.blend | 16 | Partial collapse |

Open a scene in Blender 4.5 LTS. Select a camera from **00 · Matched views** and use Ctrl+Numpad 0 to make it active. Numpad 0 toggles its view. Use F12 or Cycles Rendered mode for the lighting. The files start in solid mode with panes shown as wire outlines. The transparent material uses a white Transparent BSDF, so a clear pane has zero opacity. Its mesh remains available for future sensor or collision policies.

Open **kit.blend** to inspect 44 marked collection assets, including a fallen bookcase, scattered cartons, a tied bag and an overturned table. To reuse one, choose File → Append → kit.blend → Collection and enable Instance Collections. Each site in a scene is batched by floor and function to limit object count.

## What drives the damage

- **district.py** sets one grade per site and district condition. The light and moderate scenes change five and eleven buildings respectively. In the major quake all sixteen buildings have damage to the exterior and both featured rooms.
- **interiors.py** selects displaced contents by room use. In Atlas and Chapters, cases rotate about the front feet. Broken back panels expose the tiers. Books with covers and page blocks land in the aisles and on fallen cases. Some wall cases remain upright with gaps in their stock.
- **streets.py** positions eight dumpsters and eight pallet stacks. Lids lift, wheels shift and cartons topple into the lane. **roofs.py** models the steel escape stairs, damaged landings, ladders, meter banks and open service panels. **district.py** contains the eight alley camera poses.
- **quake.py** chooses runs of failed bays separately by storey and elevation. Surviving wall edges carry broken masonry, projecting steel or curtain wall fittings. Deformation accumulates across the selected storeys. Upper floors move with the failed support below. Masonry, concrete and glass generate different fallen pieces.
- **deck.py** cuts connected sections from corners of floors and roofs at Linden, Harbor, Alder, Spruce, Chapters, Moss, Axis and Rye. Each tear follows a segmented edge with different lengths of retained timber or reinforcing steel. Floor finishes and roof seams stop at the same outline. The slab is a closed mesh with a shared perimeter.
- **roadquake.py** keeps the primary rupture path fixed across scenarios. Secondary cracks and fine sediment follow the surface triangles, including where the road markings break. At higher local intensity, oblique pavement wedges separate. The model generates split and tilted pavement sections, a lower soil surface, slumped edges, individual rafts of asphalt, gravel, silt and utility crossings. Paint polygons are cut at section boundaries. The car pose uses four road-height samples. **streets.py** applies local damage to sidewalk slabs, curbs and fixtures. Signal poles lean with local ground movement and the most affected signals lose power.
- **architecture.py**, **landmarks.py**, **towers.py** and **brownstone.py** handle the envelopes and special roofs. **interiors.py**, **annex.py** and **roofs.py** supply reusable room and service components. **geo.py** batches the meshes and implements shader materials.

The modeled streets, buildings and furnishings have no lettering. Building names appear only in scene metadata and review captions. All modeled geometry and finishes are generated here. The generator imports no Fab or Objaverse assets, external texture files, linked scenes or existing DisasterWorld damage modules. All photos were visual references only. The street-density calibration uses [OpenStreetMap contributors](https://www.openstreetmap.org/copyright) data under the ODbL, as described in the asset plan.

## Field references and interpretation

| Source | Feature examined | Interpretation in the scene |
|---|---|---|
| [Christchurch City Libraries, Fisher’s Building](https://canterburystories.nz/collections/archives/archive1232/eqr/heritage/ccl-cs-67848) and [Christchurch street photograph](https://www.ijpr.org/2019-02-22/bricks-could-rain-down-on-your-head-during-the-next-major-quake-these-proposals-want-to-fix-that) | Loss concentrated high on one side, exposed rooms over surviving storefronts, scattered masonry | Linden loses a widening run of front and side bays. Rye loses part of one house in the row. |
| [2023 Kahramanmaraş field study, figure 15](https://link.springer.com/article/10.1007/s10518-023-01843-3#Fig15) | Irregular floor edges and partial collapse | Harbor develops a displaced intermediate floor. Alder loses height over several lower storeys and spills concrete decks across the sidewalk. |
| [Canterbury Earthquakes Royal Commission, section 3.3](https://canterbury.royalcommission.govt.nz/Interim-Report-Section-3.3) | Masonry wall loss and exposed timber structure | Split joist ends project beyond the remaining roof and floors at Linden. |
| [GNS Science report 2013/57, photos 1 and 2](https://www.trc.govt.nz/assets/Documents/Research-reviews/hazards/LiquefactionReportGNSMay2013.pdf#page=12) | Long pavement fissures in Avonside and silt deposits in Kaiapoi | Narrow breaks branch into the adjoining lanes, with patches of light sediment along them. |
| [Avondale, 2011](https://upload.wikimedia.org/wikipedia/commons/3/38/Damage_to_roads_-_Avondale.jpg) | Overlapping asphalt fragments, tilted surfaces, exposed soil | The crossing has slumped banks with partly buried pavement, offset markings and visible utilities. |
| [Anchorage Daily News, 2018](https://www.adn.com/alaska-news/2018/12/01/at-829-friday-morning-everyone-emerged-from-alaskas-big-earthquake-with-a-story-to-tell/) | Abrupt changes of grade across a failed road | The southern approach sinks and the broken edges rise to different heights. |

These are authored visual scenarios. Building grades are descriptive. The generator has no structural or geotechnical solver, magnitude mapping, rigid-body debris settling, validated contact geometry, survivor placement or Isaac Sim export. Interior plans repeat for related uses. Contents can compress with a failed storey, fragments can intersect and some fixtures remain lit. The city ends at the perimeter roads. Tall-building inspection cameras use near clipping to see past opposing façades.

## Reproduce

Use Blender 4.5.17 LTS and Python 3. Set BLENDER to the executable path if needed. The scene and kit build uses Blender’s built-in Python. The optional review requires Pillow and ReportLab in the Python environment running regenerate.py.

```sh
python3 regenerate.py --output results --threads 8
# To build the scenes and the offline review in a single pass
python3 regenerate.py --output results --threads 8 --review
# Generate a second version of the same district
python3 regenerate.py --damage-seed 17 --output variant17 --threads 8
```

The reference set uses **--damage-seed 0**. Change it to vary slab edges, glass remnants, scattered books, debris, branching fissures and the orientation of loose asphalt. Site grades, principal road rupture locations, building footprints, storey offsets and camera positions stay fixed. The scene property **damage_seed** and the per-scene JSON file record the seed.

Each command replaces the generated files in its chosen output directory. Use a new output directory to retain an earlier run. The review command removes its intermediate frames on exit. Face counts and other scene totals are recorded in per-scene JSON files. The crossing reports use metres relative to the street surface for the fifth and ninety-fifth percentile elevations.

**verify.py** reopens each scene, checks meshes and external dependencies, traces the central sight lines in 32 rooms and checks 89 stair slab openings. It also casts paired rays on either side of each sampled torn edge to detect a filled gap or missing support surface. **crosscheck.py** compares each site's geometry and light data across all scenes. It checks that the same grade preserves the site and that a new grade produces a different model. It also checks the exterior and both featured room meshes separately against the intact model for every site and verifies the 58 fixed camera poses and lens settings. The scene checks reject text objects and test both libraries for fallen shelves and spilled books on each floor.
