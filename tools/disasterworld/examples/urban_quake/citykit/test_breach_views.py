"""Test explicit openings in Python and run the ray checks in Blender."""
import sys
from itertools import islice
from math import cos, sin
from pathlib import Path
import unittest

here = Path(__file__).resolve().parent
sys.path[:0] = [str(here), str(here.parent)]
from survivors import breach

try:
    import bpy
    from mathutils import Vector
    from survivors import contact
except ImportError:
    bpy = None


def wall(x, y, nx, ny, floor=1):
    return dict(x=x,y=y,nx=nx,ny=ny,width=2.8,floor=floor)


def school():
    return dict(id='S',kind='School',asset='B1009 School major',asset_grade=2,
                rule=dict(levels=4),origin=(250.,71.,15.),yaw=.74,
                _bounds=(-14.,14.,-7.,17.))


class OpeningRecords(unittest.TestCase):
    def test_keep_prebuilt_damage_and_supplement_other_floors(self):
        b = school()
        old = breach.bays(b,2)
        self.assertTrue(old)
        self.assertEqual(breach.bays(b,1),())
        b['seismic_openings'] = [wall(14.,5.,1,0,2),wall(6.,17.,0,1)]
        combined = breach.bays(b,2)
        self.assertEqual(combined[:-1],old)
        self.assertEqual(combined[-1].opening,1)
        rear, = breach.bays(b,1)
        self.assertEqual(rear.opening,2)
        self.assertAlmostEqual(rear.z,15.003)
        for site in (dict(b,collapse=True),dict(b,asset_grade=0),dict(b,asset_grade=1)):
            self.assertFalse(breach.bays(site,1))

    def test_upper_house_with_only_a_secondary_opening(self):
        b = dict(kind='colonial',lot=dict(setback=5),origin=(4.,2.,6.),asset_grade=2,
                 rule=dict(levels=2,upper=False,span=2.4,breach=3.),
                 seismic_openings=[wall(-4.,7.,-1,0,2)])
        front, = breach.bays(b,1)
        self.assertIsNone(front.opening)
        side, = breach.bays(b,2)
        self.assertAlmostEqual(side.z,6.+.33+2.99)
        self.assertEqual(side.opening,1)


@unittest.skipUnless(bpy,'Requires Blender')
class OpeningRays(unittest.TestCase):
    def setUp(self):
        self.b = school()
        self.b['seismic_openings'] = [wall(14.,5.,1,0),wall(-14.,3.,-1,0),
                                      wall(6.,17.,0,1),wall(4.,-7.,0,-1)]
        self.case = dict(floor=1,case=55)
        self.material = bpy.data.materials.new('stone floor')
        self.addCleanup(bpy.data.materials.remove,self.material)

    def at(self, x, y, z):
        c,s = cos(self.b['yaw']),sin(self.b['yaw'])
        return Vector(self.b['origin']) + Vector((c*x-s*y,s*x+c*y,z+.003))

    def world(self, *faces):
        mesh = bpy.data.meshes.new('Breach fixture')
        self.addCleanup(bpy.data.meshes.remove,mesh)
        mesh.from_pydata([self.at(*p) for f in faces for p in f],[],
                         [tuple(range(i,i+4)) for i in range(0,len(faces)*4,4)])
        mesh.materials.append(self.material)
        ob = bpy.data.objects.new('Breach fixture',mesh)
        self.addCleanup(bpy.data.objects.remove,ob,do_unlink=True)
        bpy.context.scene.collection.objects.link(ob)
        return contact.World(bpy.context.evaluated_depsgraph_get())

    slab = [(-14,-7,0),(14,-7,0),(14,17,0),(-14,17,0)]

    def test_approach_from_each_face_on_a_rotated_lot(self):
        world = self.world(self.slab)
        def run(seed):
            return list(islice(breach.proposals(world,self.b,self.case,seed),4))
        points = run(23)
        self.assertEqual(points,run(23))
        self.assertNotEqual(points,run(24))
        self.assertEqual(len(points),4)
        for i,w in enumerate(self.b['seismic_openings'],1):
            x,y,nx,ny = (w[k] for k in ('x','y','nx','ny'))
            eye = self.at(x+3*nx,y+3*ny,1.5)
            target = self.at(x-nx,y-ny,1.2)
            hit = breach.crossing(world,self.b,1,eye,[target])
            self.assertEqual(hit.opening,i)
            self.assertFalse(breach.visible(world,self.b,2,eye,target))
            self.assertFalse(breach.visible(world,self.b,1,target,eye))
            centre = self.at(x-.97*nx,y-.97*ny,0.)
            self.assertEqual(sum((Vector(p)-centre).length < .68 for p,a in points),1)

    def test_blocked_aperture_and_missing_support(self):
        # The ray at head height clears the sill but a torso-width breach fails.
        self.b['seismic_openings'] = [wall(14.,5.,1,0)]
        world = self.world(self.slab,[(14,2,0),(14,8,0),(14,8,.7),(14,2,.7)])
        self.assertFalse(breach.visible(world,self.b,1,self.at(17,5,1.5),self.at(13,5,1.2)))
        self.assertFalse(list(breach.proposals(world,self.b,self.case,23)))
        # A valid ground floor must never be used for an absent upper floor.
        self.b.update(seismic_openings=[wall(14.,5.,1,0,2)])
        self.assertTrue(any(b.opening for b in breach.bays(self.b,2)))
        self.assertFalse(list(breach.proposals(world,self.b,dict(self.case,floor=2),23)))


if __name__ == '__main__':
    unittest.main(argv=[__file__])
