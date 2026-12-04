"""Lay the packaged twin out for release: one scene with nobody in it, and the people as layers on top.

    python release.py [--zip]     # data/dist/disaster_city (package.py --scene all) -> data/release/disaster_city[.zip]

  disaster_city.usda                      the scene, nobody in it (dist's disaster_city_empty.usda)
  disaster_city_autumn.usda               the autumn look: overrides on that scene, as packaged
  people/video.usd, people/v<k>.usd       people only, at /World/people: the video's survivors, the generated variants
  disaster_city_video.usda, disaster_city_v<k>.usda
                                          no prims of their own: one people file layered over the scene

A people file works on either look, so there is no autumn copy of each placement: add it as a sublayer,
or reference its /World/people at <scene>/people (the launch script's DISASTER_CITY_PEOPLE does).
Everything else is hard-linked from dist, so the release costs no extra disk. Needs only pip usd-core.
"""
import json, os, shutil, sys
from pathlib import Path
from pxr import Sdf, UsdUtils

from _paths import DATA

dist, out = DATA / "dist/disaster_city", DATA / "release/disaster_city"
people = {"video": "people.usd", **{p.stem[len("people_"):]: p.name for p in sorted(dist.glob("people_v*.usd"))}}
roots = {"disaster_city.usda", "disaster_city_empty.usda", "manifest.json", *people.values(),
         *(f"disaster_city_{k}.usda" for k in people)}

if out.exists(): shutil.rmtree(out)
for f in sorted(p for p in dist.rglob("*") if p.is_file() and str(p.relative_to(dist)) not in roots):
    dst = out / f.relative_to(dist); dst.parent.mkdir(parents=True, exist_ok=True); os.link(f, dst)
shutil.copy2(dist / "disaster_city_empty.usda", out / "disaster_city.usda")
scene = Sdf.Layer.FindOrOpen(str(out / "disaster_city.usda"))

def stage_metadata(layer):
    # read from the file that is opened, not from its sublayers, so every file repeats it
    layer.defaultPrim = scene.defaultPrim
    for key in ("upAxis", "metersPerUnit"): layer.pseudoRoot.SetInfo(key, scene.pseudoRoot.GetInfo(key))

(out / "people").mkdir()
for name, src in people.items():
    # dist's people file has the people at /people, for referencing. A layer has them where they
    # go in the scene, /World/people, so that it stacks on a scene as it is.
    packed = Sdf.Layer.FindOrOpen(str(dist / src))
    layer = Sdf.Layer.CreateNew(str(out / "people" / f"{name}.usd"))
    stage_metadata(layer)
    world = Sdf.PrimSpec(layer, scene.defaultPrim, Sdf.SpecifierOver)
    Sdf.CopySpec(packed, f"/{packed.defaultPrim}", layer, world.path.AppendChild("people"))
    def up(path):                           # one folder down, so the person models are one folder up
        assert path.startswith("./"), path
        return "../" + path[2:]
    UsdUtils.ModifyAssetPaths(layer, up); layer.Save()

    root = Sdf.Layer.CreateNew(str(out / f"disaster_city_{name}.usda"))
    root.subLayerPaths[:] = [f"./people/{name}.usd", "./disaster_city.usda"]      # strongest first
    stage_metadata(root); root.customLayerData = scene.customLayerData
    root.Save()

manifest = json.loads((dist / "manifest.json").read_text())
manifest["geometry_file"] = "disaster_city.usda"
for v in manifest["variants"].values():
    if v["stage_file"] == "disaster_city.usda": v["stage_file"] = "disaster_city_video.usda"
(out / "manifest.json").write_text(json.dumps(manifest, indent=2))

n = sum(1 for p in out.rglob("*") if p.is_file())
print(f"{n} files -> {out}; people: {', '.join(people)}")
if "--zip" in sys.argv:
    print("zip ->", shutil.make_archive(str(out.parent / "disaster-city"), "zip", out.parent, out.name))
