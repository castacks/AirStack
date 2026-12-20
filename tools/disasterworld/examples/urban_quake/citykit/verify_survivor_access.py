"""Run headless with blender -b --factory-startup -t 2 --python-exit-code 1 -P verify_survivor_access.py."""
import sys
from pathlib import Path
import unittest
from types import SimpleNamespace

import bpy
from mathutils import Matrix,Vector

sys.path.insert(0,str(Path(__file__).resolve().parent))
from survivors.access import certify,certify_partial,compatible,through_glass
from survivors.contact import World,eligible


class Building:
    """Small Blender scene with controlled geometry and one doorway or window."""

    def __init__(self,yaw=.0,offset=(.0,.0,.0),opening=0.,sill=.0,glass=False,
                 roof=True,depth=2.2,gap=False):
        bpy.ops.wm.read_factory_settings(use_empty=True)
        self.xf = Matrix.Translation(Vector(offset)) @ Matrix.Rotation(yaw,4,'Z')
        self.site = dict(_bounds=(-4.,4.,-3.,3.),origin=offset,yaw=yaw,height=3.1)
        self.box((0,0,-.08),(8.,6.,.16),'stone floor')
        self.box((0,-7.5-(.39 if gap else 0),-.1),(24.,9.-(.78 if gap else 0),.2),'tarmac')
        if roof:
            self.box((0,0,3.1),(8.2,6.2,.2))
        self.box((0,3,1.5),(8.2,.2,3.1))
        for sign in (-1,1):
            self.box((4*sign,0,1.5),(.2,6.,3.1))
            self.box((sign*(2.+opening*.25),-3,1.5),(4.-opening*.5,.2,3.1))
        if opening:
            self.box((0,-3,(depth+3.1)/2),(opening,.2,3.1-depth))
            if sill:
                self.box((0,-3,sill/2),(opening,.2,sill))
            if glass:
                self.box((0,-3,(depth+sill)/2),(opening,.025,depth-sill),'glass')

    def box(self,center,size,material='wall'):
        bpy.ops.mesh.primitive_cube_add(size=1)
        ob = bpy.context.object
        ob.matrix_world = self.xf @ Matrix.Translation(Vector(center)) @ Matrix.Diagonal(Vector((*size,1)))
        ob.data.materials.append(bpy.data.materials.get(material) or bpy.data.materials.new(material))

    def witness(self,point=(0.,0.,.003),water=lambda x,y:None,context='inside'):
        body = SimpleNamespace(head=Vector((0.,0.,1.54)),chest=Vector((0.,0.,1.16)))
        world = World(bpy.context.evaluated_depsgraph_get())
        pose = self.xf @ Matrix.Translation(Vector(point))
        ans = certify(world,body,pose,self.site,context,water)
        if ans:
            eye = Vector(ans['observation'])
            for marker in [body.head,body.chest]:
                assert not world.cast(eye,pose @ marker-eye)
        return ans

    def baffle(self):
        self.box((.74,-2.37,1.5),(.16,1.34,3.))


class Visibility(unittest.TestCase):
    def test_soot_does_not_remove_structurally_intact_floor(self):
        for name,expected in [('Soot plank floor.003',True),('Char stone floor',True),
                              ('Soot table',False),('Char furniture',False)]:
            mat = bpy.data.materials.new(name)
            self.assertEqual(eligible((Vector(),Vector((0,0,1)),mat),True), expected)

    def test_staggered_unit_door_uses_actual_frontage(self):
        from residential_failure import attached_layout
        from survivors.placement import _site,_proposals
        for kind,asset in [('apartments',5),('apartments',1021),('terrace',1003)]:
            lot = dict(seed=asset,w=49,d=46)
            layout,_ = attached_layout(kind,asset,49,46)
            site = dict(id='parcel',kind=kind,lot=lot,rule=layout,origin=(0,0,0),
                        x=layout['center'],y=layout['setback'],yaw=0.,
                        width=layout['span'],depth=layout['back']-layout['setback'])
            seen = set()
            for i in range(64):
                q = dict(case=i,zone='door',floor=1)
                b = _site(site,q,23)
                j = b['_unit']-1
                seen.add(j)
                (x,y,z),_ = next(_proposals(b,q,23,None,[]))
                left = layout['center']-layout['span']/2+j*layout['pitch']
                self.assertAlmostEqual(x,left+layout['pitch']/4)
                self.assertAlmostEqual(y,layout['setback']+(j%2)*layout['stagger']+1.22)
                self.assertEqual(_site(site,q,23),b)
            self.assertEqual(seen,set(range(layout['units'])))

    def test_inside_only_sightline_fails(self):
        self.assertIsNone(Building().witness())

    def test_street(self):
        w = Building().witness((0,-4.,.003),context='frontage')
        self.assertEqual(w['access'],'outside_ground')
        self.assertEqual(w['sight_rays'],4)

    def test_broken_window_and_intact_glass(self):
        w = Building(yaw=.8,offset=(9,-18,1.1),opening=2.,sill=.9).witness()
        self.assertEqual(w['access'],'outside_ground')
        self.assertIsNone(Building(opening=2.,sill=.9,glass=True).witness())

    def test_open_roof_can_be_seen_by_drone(self):
        self.assertEqual(Building(roof=False).witness()['access'],'outside_air')

    def test_enclosed_observer_is_rejected(self):
        b = Building(opening=2.,sill=.9)
        b.box((0.,-6.,3.1),(17.,7.,.2))
        self.assertIsNone(b.witness())

    def test_upper_storey_window_has_a_drone_witness(self):
        b = Building(opening=2.,sill=.9)
        for obj in bpy.context.scene.objects:
            if obj.data.materials[0].name!='tarmac':
                obj.location.z += 10.8
        b.site['height'] += 10.8
        self.assertEqual(b.witness((0.,0.,10.803))['access'],'outside_air')

    def test_no_underwater_observers(self):
        b = Building(opening=2.,sill=.9)
        self.assertIsNone(b.witness(water=lambda x,y:5. if y < -3. else None))

    def test_peephole_is_not_enough(self):
        self.assertIsNone(Building(opening=.025).witness())

    def test_glass_door_blocks_a_view_and_entry(self):
        self.assertIsNone(Building(opening=1.1,glass=True).witness())

    def test_one_optically_clear_pane_allows_observation_only(self):
        room = Building(opening=2.,sill=.9)
        mat = bpy.data.materials.new('glass')
        mat.use_nodes = True
        mat['glazed'] = True
        nodes = mat.node_tree.nodes
        clear = nodes.new('ShaderNodeBsdfTransparent')
        mat.node_tree.links.new(clear.outputs[0],nodes.get('Material Output').inputs[0])
        def pane(y):
            mesh = bpy.data.meshes.new('thin pane')
            mesh.from_pydata([(-1,y,.9),(1,y,.9),(1,y,2.2),(-1,y,2.2)],[],[(0,1,2,3)])
            mesh.materials.append(mat)
            bpy.context.scene.collection.objects.link(bpy.data.objects.new('window',mesh))
            return World(bpy.context.evaluated_depsgraph_get())
        world = pane(-3.)
        eye = Vector((0,-5.65,1.48))
        head,chest = Vector((0,0,1.54)),Vector((0,0,1.16))
        self.assertTrue(through_glass(world,eye,head,chest))
        self.assertFalse(through_glass(world,Vector((0,-9,1.48)),head,chest))
        body = SimpleNamespace(head=head,chest=chest,landmarks={})
        view = certify_partial(world,body,Matrix.Identity(4),room.site,'inside',lambda x,y:None)
        self.assertEqual(view['visibility'],'through_glass')
        self.assertEqual(view['access'],'outside_ground')
        self.assertIsNone(room.witness())
        # Re-evaluate geometry for each change. An old dependency graph
        # holds its own copy of the source material.
        sheet = bpy.data.objects['window'].data
        soot = mat.copy()
        soot.name = 'Soot glass'
        sheet.materials[0] = soot
        self.assertFalse(through_glass(World(bpy.context.evaluated_depsgraph_get()),eye,head,chest))
        sheet.materials[0] = mat
        self.assertTrue(through_glass(World(bpy.context.evaluated_depsgraph_get()),eye,head,chest))
        self.assertFalse(through_glass(pane(-2.96),eye,head,chest))
        bpy.data.objects.remove(bpy.data.objects['window.001'],do_unlink=True)
        room.box((0,-2.7,1.5),(.7,.1,2.8))
        self.assertFalse(through_glass(World(bpy.context.evaluated_depsgraph_get()),eye,head,chest))

    def test_enter_an_open_door_to_see_behind_partition(self):
        b = Building(yaw=1.22,offset=(12.4,3.,-1.6),opening=1.1)
        b.baffle()
        q = b.witness((2.5,-.84,.003))
        self.assertEqual(q['access'],'open_entry')
        steps = [b.xf.inverted() @ Vector(p) for p in q['approach']]
        self.assertLess(steps[0].y,-3.5)
        self.assertGreater(steps[-1].y,-3.)
        self.assertLess(max((b-a).length for a,b in zip(steps,steps[1:])),.25)

    def test_rubble_water_void_window_and_low_lintel_block_entry(self):
        for kind in ('rubble','water','gap','sill','lintel','too_narrow'):
            with self.subTest(kind=kind):
                b = Building(opening=.48 if kind=='too_narrow' else 1.1,
                             depth=1.41 if kind=='lintel' else 2.2,
                             gap=kind=='gap',sill=.72 if kind=='sill' else 0.)
                b.baffle()
                if kind=='rubble':
                    b.box((0,-3.,.23),(1.2,.75,.46),'rubble')
                self.assertIsNone(b.witness((2.5,-.84,.003),
                    water=lambda x,y:.25 if kind=='water' and y<-3. else None))

    def test_another_person_must_not_block_sight_or_approach(self):
        def person(x,y):
            row = dict(position=(x,y,0.),head=(x,y,1.47),chest=(x,y,1.2),radius=.35,
                       observation=(x,y-4.,1.45),approach=[(x,y-4.,0.),(x,y-4.22,0.)])
            return row,(Vector((x,y,.96)),.97)
        a = person(0.,0.)
        for intruder in (person(0.,-2.5),person(0.,-4.5)):
            self.assertFalse(compatible(*intruder,[a]))
            self.assertFalse(compatible(*a,[intruder]))
        self.assertTrue(compatible(*person(3.,-2.),[a]))


if __name__=='__main__':
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Visibility))
    if not result.wasSuccessful():
        raise RuntimeError('Survivor access checks failed')
