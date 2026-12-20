"""Blender fixtures for partially covered survivors. Run with -P verify_survivor_partial.py."""
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
from survivors import access, contact
from verify_survivor_access import Building


def proxy(width=.15, part='right_arm', mesh=True):
    """A prone test shape with one extremity extending past x=.2 metres."""
    vertices, faces = [], []

    def box(x0,x1,w,h):
        base = len(vertices)
        vertices.extend((x,y,z) for z in (0.,h) for x,y in
                        ((x0,-w/2),(x1,-w/2),(x1,w/2),(x0,w/2)))
        for face in ((0,3,2,1),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)):
            faces.append(tuple(base+i for i in face))

    box(-.68,-.44,.19,.22)
    box(-.44,.17,.34,.26)
    if mesh:
        box(.15,.81,width,.10)
    return SimpleNamespace(
        head=Vector((-.55,0.,.11)),chest=Vector((-.22,0.,.13)),
        tree=BVHTree.FromPolygons(vertices,faces),
        landmarks={part:[Vector((x,0.,.05)) for x in (.35,.45,.56,.67,.75)]})


def example(name='Collapse / fragment', context='rubble_void', extent=.22, hidden_hand=False, **options):
    building = Building(yaw=.73,offset=(333.4,-191.5,8.3),roof=False)
    if name:
        building.box(((extent-1.2)/2,0.,.65),(1.2+extent,3.,.16),name)
    body = proxy(**options)
    if hidden_hand:
        body.landmarks['right_hand'] = [Vector((-.25,0.,.06))]
    world = contact.World(bpy.context.evaluated_depsgraph_get())
    matrix = building.xf @ Matrix.Translation(Vector((0.,0.,.003)))
    row = access.certify_partial(world,body,matrix,building.site,context,lambda x,y:None)
    if row:
        row.update(head=tuple(matrix @ body.head),chest=tuple(matrix @ body.chest),context=context)
    return world, body, matrix, row


class PartialVisibility(unittest.TestCase):
    def test_exposed_arm_and_leg(self):
        for part in ('right_arm','left_leg','right_hand','left_foot'):
            with self.subTest(part=part):
                world, body, matrix, row = example(part=part)
                self.assertIsNotNone(row)
                self.assertEqual(row['visibility'],'partial')
                self.assertEqual(row['visible_part'],part)
                self.assertEqual(row['occluded_part'],'head_and_chest')
                self.assertEqual(row['sight_rays'],5)
                self.assertTrue(access.verify_partial(world,body.tree,matrix,row))

    def test_no_fabricated_view(self):
        for options in (dict(extent=1.35),dict(mesh=False),dict(width=.018),dict(name=None)):
            with self.subTest(options=options):
                self.assertIsNone(example(**options)[3])

    def test_furniture_can_obscure_but_cannot_count_as_collapse(self):
        self.assertIsNone(example(name='oak')[3])
        self.assertIsNotNone(example(name='oak',context='inside')[3])

    def test_hidden_hand_does_not_hide_the_entire_arm(self):
        row = example(name='oak',context='inside',hidden_hand=True)[3]
        self.assertEqual(row['visible_part'],'right_arm')
        self.assertEqual(row['occluded_part'],'head_and_chest')

    def test_replay_rejects_changed_target_or_obstruction(self):
        world, body, matrix, row = example()
        self.assertIsNotNone(row)
        points = row['visible_points']
        altered = dict(row,visible_points=[points[0]]*5)
        self.assertFalse(access.verify_partial(world,body.tree,matrix,altered))
        self.assertFalse(access.verify_partial(world,body.tree,matrix,dict(row,occluded_part='chest')))
        self.assertFalse(access.verify_partial(world,proxy(mesh=False).tree,matrix,row))

    def test_other_people_must_leave_exposed_limb_visible(self):
        row = dict(observation=(0.,-4.,1.),approach=[],head=(-1.,0.,1.),chest=(-1.,0.,.7),
                   visible_points=[(1.,0.,1.)])
        self.assertFalse(access._clear(row,(Vector((.5,-2.,1.)),.15)))
        self.assertTrue(access._clear(row,(Vector((-.5,-2.,1.)),.15)))


if __name__=='__main__':
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(PartialVisibility)
    if not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful():
        raise RuntimeError('Partial survivor visibility checks failed')
