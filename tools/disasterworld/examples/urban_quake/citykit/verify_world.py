"""Exercise every road and car family independently of the sampled district.

Run from citykit with blender -b --factory-startup --python-exit-code 1 -P verify_world.py
"""
from pathlib import Path
import os
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ.setdefault('CITY_DIR', os.getcwd())
import bpy
from district_scene import build, geo, land, realm, shelter, standard_block, streets, template


def verify():
    build.setup()
    land.init()
    geo.start("World checks")
    assert geo.mats['glass'].get('glazed')
    for index in range(16):
        for grade in range(4):
            key = ('street', index, grade)
            part = template(key, realm.strip, index, grade)
            assert template(key, realm.strip, index, grade) == part
            meshes = [obj.data for obj in part.all_objects if obj.type == 'MESH']
            assert meshes, key
            if grade:
                # A raised lip must exist along the rupture, away from the curbs.
                heights = [v.co.z for mesh in meshes for v in mesh.vertices
                           if abs(v.co.y) < 3.5]
                assert max(heights) > realm.Z + .01, key
    cases=[False, True, (1,0,'glass',-1), (2,1,'concrete',1),
           (2,-1,'brick',-1), (2,0,'timber',1)]
    for variant,spec in enumerate(streets.FLEET):
        slope,bank,z=spec.fit(lambda x,y:4.75+.093*x-.047*y)
        for a,b in zip((slope,bank,z),(.093,-.047,4.75)):
            assert abs(a-b)<1e-6, (variant,a,b)
        for hit in cases:
            vehicle=template(('car',streets.AUTO[0],variant,hit), streets.car, streets.AUTO[0], variant, hit)
            assert len(vehicle.objects)==1 and geo.warp is None
            ob=vehicle.objects[0]
            assert ob['vehicle_type']==spec.kind
            assert not any(o.type=='FONT' for o in vehicle.all_objects)
            if not hit:
                vertices=ob.data.vertices
                length=max(v.co.x for v in vertices)-min(v.co.x for v in vertices)
                assert abs(length-spec.length)<.065,(spec.kind,length)
                assert abs(max(v.co.z for v in vertices)-spec.height)<.066
                for axle in spec.axles:
                    for side in (-1,1):
                        assert any(abs(v.co.x-axle)<.002 and abs(v.co.z)<.002 and
                                   abs(v.co.y-side*spec.track/2)<.09 for v in vertices)
    import street_props
    for kind in street_props.KINDS:
        for variant in range(3):
            for hit in (False, True):
                assert street_props.place(kind, 0, 0, variant=variant, damaged=hit).instance_collection.objects
    standard_block(3, True)
    # Street trees must clear the building envelope on every side of the block.
    trees = [o for o in geo.parent.objects if o.instance_collection
             and o.instance_collection.name.startswith("Shared ('tree',")]
    assert len(trees) == 8
    for tree in trees:
        axis = 0 if abs(tree.location.x) > 30 else 1
        for child in tree.instance_collection.objects:
            if child.type == 'MESH':
                transform = tree.matrix_basis @ child.matrix_basis
                assert all(abs((transform @ v.co)[axis]) > 30.17 for v in child.data.vertices)
    shelter()
    geo.flush()
    for mesh in bpy.data.meshes:
        assert not mesh.validate(clean_customdata=False), mesh.name
    print('CHECKED 64 road segments, 24 vehicle states, alley and bus stop,',
          len(bpy.data.meshes), 'meshes')


if __name__ == '__main__':
    verify()
