# DisasterWorld survivors

The city generator uses the [damage-weighted search workload](../HAZARD_SURVIVORS.md) and [MakeHuman population](../WORLD.md#people-in-the-generated-scene). The rigs remain editable in the source libraries. Scene assembly freezes the clothed pose before checking it against the environment. Use `survivor_id` to join the exported person to the matching entry in the scene's `.survivors.json` file.

To rebuild the cast, install MPFB for Blender 4.5 with the MakeHuman system asset pack. Run `generate_cast.py` as shown in its module docstring in a fresh output directory. The script checks asset metadata and writes the source inventory, batch records and index alongside the rig libraries. Assembly of an existing cast does not require MPFB.

## Standalone procedural rig demo

These optional adult characters use original procedural meshes, clothing and armatures generated in Blender. They load without external models, image textures or add-ons. Running the demo leaves the city generator and its existing scenes unchanged.

| Variant | Clothing | Example pose | Seed |
| --- | --- | --- | --- |
| 0 | Orange shell, cargo trousers | `signal` | 13 |
| 1 | Teal hoodie, joggers | `sit` | 16 |
| 2 | Rolled utility shirt, work boots | `kneel` | 19 |
| 3 | Burgundy pullover, dark trousers | `walk` | 22 |

All four also support `neutral` (standing A-pose) and `rest` (lying on the back). Each survivor has 39 forward-kinematic bones, including controls for the neck, shoulders, hands, finger joints, feet and toes. The two clavicle bones drive the arm chains. The remaining 37 bones have direct skin weights. Hair and facial features move with the head. Expressions are fixed.

## Pose an existing character

Open `Survivors.blend` in Blender. Each numbered collection contains one rig and its clothed mesh. The separate Studio collection contains the floor, camera and lights. Use **File → Append → Collection** to bring a single survivor into a scene.

1. Select the armature in the Outliner.
2. Enable viewport overlays with **Shift Alt Z** if they are hidden. In Armature Data Properties, enable **Viewport Display → In Front** to see bones through the clothing.
3. In Pose Mode, rotate bones with **R**. Use **Alt R** on selected bones to clear rotations. The supplied poses are static.
4. Adjust the armature object to position the whole character.

## Build the example

Run in a fresh background process from the directory containing `survivors/`. The command generates the editable Blender file, a static USD snapshot and the review image. Omit `--render` to skip the image. This was checked in Blender 4.5.17 LTS.

```bash
blender -b --factory-startup --python-exit-code 1 -P survivors/demo.py -- --out ./example --render
```

## Generate inside a scene

In Blender's Python console, make the folder containing `survivors/` importable. Run in Object Mode with the target collection visible and editable.

```python
import sys

sys.path.insert(0, "/absolute/path/to/citykit")
from survivors import create_survivor, set_pose, freeze

rig = create_survivor(seed=19, variant=2, pose="kneel", location=(5.0, 9.0, 1.25), yaw=0.4)
set_pose(rig, "sit")
snapshot = freeze(rig)
```

Coordinates are metres with Z up. At zero yaw the character faces −Y. Yaw is in radians about +Z. Horizontal coordinates locate the projected pelvis. The lowest deformed vertex is placed on the specified floor Z. Supply the local ground height and check surface contact manually on stairs, rubble and sloping surfaces. Pose presets reset manual bone rotations. Their placement defaults to the last coordinates and yaw passed to the generator.

The seed selects the variant when omitted and varies stature and cloth folds. Supply `height` in metres to override the nominal stature. Shoe soles, hair and body posture affect the measured height.

`freeze` creates a separate, unparented evaluated mesh in the same position. The original stays editable. Export only the snapshot to prevent overlapping surfaces. The demo USD contains four static meshes with Preview Surface materials. Blender's procedural fabric bump detail may differ in USD viewers. The demo checks the reopened stage for mesh count, skeletons and animation samples.

The characters are designed for scene-scale search and rescue. They have no collision, injury simulation, automatic terrain adaptation or motion solver. Check for clothing overlap and hand contact after large joint rotations, especially on tightly bent limbs.
