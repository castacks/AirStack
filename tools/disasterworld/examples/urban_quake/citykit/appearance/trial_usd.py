"""Export an NVIDIA trial .blend as a static .usdc with local texture references.

The standard world exporter now consumes saved image paths automatically.
Use this standalone command to point an existing trial at a different copy
of the material packs. --kit locates the directory containing usd_export.py.
"""
import argparse
from pathlib import Path
import sys
import tempfile

import bpy
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

sys.path.insert(0,str(Path(__file__).resolve().parent))
from nvidia_trial import resolve

T = Sdf.ValueTypeNames


def paint(material, images):
    prim = material.GetPrim()
    def attr(key):
        return prim.GetAttribute("userProperties:"+key).Get()
    tile = attr('trial_tile')
    if not tile:
        return False
    out = material.ComputeSurfaceSource()[0]
    stage = prim.GetStage()
    def shader(name,kind):
        node = UsdShade.Shader.Define(stage,prim.GetPath().AppendChild(name))
        node.CreateIdAttr(kind)
        return node
    uv = shader('Coordinates','UsdPrimvarReader_float2')
    uv.CreateInput('varname',T.String).Set('st')
    st = uv.CreateOutput('result',T.Float2)

    def sample(role,channel,scale,bias):
        tex = shader('Map_'+role,'UsdUVTexture')
        tex.CreateInput('file',T.Asset).Set(Sdf.AssetPath(str(images[tile][role])))
        tex.CreateInput('sourceColorSpace',T.Token).Set('sRGB' if role=='color' else 'raw')
        tex.CreateInput('st',T.Float2).ConnectToSource(st)
        tex.CreateInput('scale',T.Float4).Set(Gf.Vec4f(*scale,1.))
        tex.CreateInput('bias',T.Float4).Set(Gf.Vec4f(*bias,0.))
        for a in ('wrapS','wrapT'):
            tex.CreateInput(a,T.Token).Set('repeat')
        return tex.CreateOutput(channel,T.Float3 if channel=='rgb' else T.Float)

    # Preview Surface supports direct PBR maps, without Cycles shader layers.
    base = out.CreateInput('diffuseColor',T.Color3f)
    gain = attr('trial_gain')
    rgb = (gain,)*3
    if attr('trial_tint') and base.Get() is not None:
        rgb = tuple(gain*x for x in base.Get())
    base.ConnectToSource(sample('color','rgb',rgb,(0.,)*3))
    strength = attr('trial_strength')
    normal = sample('normal','rgb',(2*strength,2*strength,2.),(-strength,-strength,-1.))
    out.CreateInput('normal',T.Normal3f).ConnectToSource(normal)
    for role,channel in [('orm','g'),('multi','r')]:
        if role in images[tile]:
            wet = .48 if attr('dw_rain') else 1.
            scale,bias = (.5,.4) if attr('dw_ground')=='asphalt' else (1.,0.)
            rough = sample(role,channel,(scale*wet,)*3,(bias*wet,)*3)
            out.CreateInput('roughness',T.Float).ConnectToSource(rough)
    return True


def verify(path, expected):
    stage = Usd.Stage.Open(str(path))
    if not stage or stage.GetCompositionErrors() or stage.GetRootLayer().ListAllTimeSamples():
        raise ValueError("Expected a static USD scene without composition errors")
    uv_count = count = 0
    files = set()
    for p in stage.Traverse():
        if p.IsA(UsdGeom.Mesh) and p.HasAttribute('primvars:st'):
            uv_count += 1
        if not p.IsA(UsdShade.Material) or not p.HasAttribute('userProperties:trial_tile'):
            continue
        count += 1
        bsdf = UsdShade.Material(p).ComputeSurfaceSource()[0]
        for key in ('diffuseColor','normal','roughness'):
            if key=='roughness' and p.GetAttribute('userProperties:trial_tile').Get()=='tweed':
                continue
            node = bsdf.GetInput(key).GetConnectedSource()
            if not node or UsdShade.Shader(node[0].GetPrim()).GetIdAttr().Get()!='UsdUVTexture':
                raise ValueError(f'Missing {key} map on {p.GetPath()}')
            asset = node[0].GetInput('file').Get()
            if not asset.resolvedPath:
                raise ValueError(f'Unresolved texture {asset}')
            files.add(asset.resolvedPath)
    if not uv_count or not count or count != expected:
        raise ValueError("Missing UV or material data")
    print('Verified',count,'mapped shaders,',len(files),'external textures,',uv_count,'UV meshes')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--kit',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--materials',type=Path,required=True)
    args = parser.parse_args(sys.argv[sys.argv.index('--')+1:])
    sys.path.insert(0,str(args.kit.resolve()))
    import usd_export
    dest = args.out.resolve()
    if not bpy.context.scene.get('nvidia_trial') or dest.suffix!='.usdc' or dest.exists():
        parser.error('Use a trial .blend and choose an unused .usdc output path')
    dest.parent.mkdir(parents=True,exist_ok=True)
    images = resolve(args.materials.resolve(),{m['trial_tile'] for m in bpy.data.materials if m.get('trial_tile')})
    with tempfile.TemporaryDirectory(dir=dest.parent) as scratch:
        path = Path(scratch)/dest.name
        usd_export.export(str(path), mapped_images=images)
        usd_export.publish(path, dest)


if __name__=='__main__':
    main()
