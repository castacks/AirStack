# Materials and furniture in DisasterWorld

Blender 4.5 LTS can use selected textures from NVIDIA Base Materials and vMaterials 2.4 and furniture from NVIDIA Residential. The original DisasterWorld buildings, city layouts and asset packs stay intact. These scripts use no NVIDIA buildings, city demos or characters.

## Set up the optional local cache

From the directory containing `world.py`, set `assets` to the folder containing `city/` and `suburban/`. Use `assets=./results` in a source checkout or `assets=../..` from the packaged generator's `source/citykit/` directory. Review the terms of the [NVIDIA packs](https://docs.omniverse.nvidia.com/usd/latest/usd_content_samples/downloadable_packs.html) before downloading or redistributing their contents. The cache is local and separate from the generator release.

```bash
assets=./results
python3 appearance/fetch_materials.py --out "$assets/vendor"
python3 appearance/fetch_residential.py --out "$assets/vendor"
```

These commands download the selected files and check their SHA-256 hashes. Each command can run independently. Add `--verify-only` for an offline integrity check. To read local ZIPs, pass `--base-archive` and `--vmaterials-archive` to the material fetcher and `--archive` to the furniture fetcher. For a smaller cache, specify a named subset such as `--surfaces Asphalt Grass_Cut Stucco`.

## Assemble a scene

```bash
python3 world.py --assets "$assets" --locality urban --width 200 --depth 200 \
  --seed 23 --disaster earthquake --level 2 --out ./assembled --usd
```

- By default the generator looks under `$assets/vendor/Materials` and `$assets/vendor/Assets/ArchVis/Residential`. Generation itself works offline. Each missing texture set or unavailable piece of furniture keeps its DisasterWorld equivalent.
- For unpacked packs elsewhere, pass `--materials /path/to/Materials` and `--residential /path/to/Residential`. The former contains `Base/` and/or `vMaterials_2/`. The latter contains `Furniture/` and `Lighting/`. Some furniture textures require a writable cache to create adjacent PNG copies of TGA images.
- Use `--appearance original` with a separate output directory to compare against the built-in finishes and furniture for the same layout, damage and seed.
- Omit `--usd` for Blender only. Static USD stages use absolute references for local NVIDIA images. Keep these paths available, or regenerate the stage with the new cache location. Keep any companion `survivor_textures/` alongside the USD file. USD Preview Surface approximates Blender shader layers. In particular, procedural swatches can lose details such as mortar lines in USD.

## What changes

The default catalog covers 22 finishes with 65 maps. The material pass validates each complete set before use and projects UVs in metres. Painted panels, siding, upholstery and roofs retain color variation. The four red through terracotta brick finishes (`brick0` to `brick3`) keep the original Blender course and mortar shaders. The two remaining brick palettes use gray or brown NVIDIA maps. The code retains the original glass, fire deposits, charred materials and debris shading. Pavement retains its rain response. NVIDIA images feed Blender Principled BSDF shaders. Blender does not evaluate MDL here.

`maps.json` also records the earlier `Brick_Wall_Red` and `clinker` sets so older review files can be reopened. The fetcher skips both unless requested explicitly.

Residential furniture can replace matched lounge, dining, café, library and desk furniture in intact rooms. The seven selected assets are the Maplewood chair and sofa, EastRural chair, desk chair, Appleseed end table, Midtown coffee table and BlackTableLamp. The replacement pass checks the original geometry, skips disrupted placements and retains the furniture's source UVs. It leaves the room lighting unchanged. The generator records the instance count, number of replacements and affected buildings as Blender scene properties `furniture_objects`, `furniture_replacements` and `furniture_buildings` when the pass runs.

## Standalone comparisons

To apply just the material pass to an unmodified assembled `.blend`, choose fresh output paths and run the following commands from the same folder.

```bash
blender -b scene.blend --python-exit-code 1 -P appearance/nvidia_trial.py -- \
  --materials "$assets/vendor/Materials" --out trial.blend
python3 usd_export.py trial.blend --out trial.usdc --blender blender
```

For the original B0001 lounge comparison, use the complete generator kit or the source checkout's `citykit` directory with its built results. This separate script renders just the two chairs, end table and lamp replacement from the first review.

```bash
blender -b --factory-startup --python-exit-code 1 -P appearance/furniture_review.py -- \
  --kit /path/to/scene-generator --residential "$assets/vendor/Assets/ArchVis/Residential" \
  --out ./lounge-review
```
