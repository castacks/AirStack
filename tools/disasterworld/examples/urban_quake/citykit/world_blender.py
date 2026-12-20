"""Blender backend for a saved disasterworld.scene/1 plan."""
from collections import defaultdict
import json,os,sys
from pathlib import Path
from math import pi,cos,sin,hypot
here=Path(__file__).resolve().parent
sys.path[:0]=[str(here),str(here.parent)]
import bpy,geo,build,landscape as land,fronts,finishes,botany
import suburb_scene as suburb, hazard_effects
from mathutils import Vector


def _packed(p):
    return p.get('seismic_base_asset',p['asset'])


def collections(d,root):
    from flood_buildings import floor_depth
    requests=defaultdict(set)
    for p in d['buildings']:
        if not p.get('collapse'):requests[p['library']].add(_packed(p))
    lookup={}
    for index,(library,names) in enumerate(requests.items(),1):
        file=(root/library).resolve()
        if not file.is_relative_to(root) or file.suffix!='.blend':raise ValueError(file)
        with bpy.data.libraries.load(str(file),link=False) as (src,dst):
            assert names.issubset(src.collections),(file,names.difference(src.collections))
            dst.collections=sorted(names)
        for name,part in zip(sorted(names),dst.collections):
            if part.asset_data:part.asset_clear()
            part.use_fake_user=False
            lookup[library,name]=part
        if len(requests)>5 and (index%5==0 or index==len(requests)):
            print(f'LOADED {index}/{len(requests)} building libraries',flush=True)
    geo.start('Parcels')
    for index,p in enumerate(d['buildings'],1):
        if p.get('collapse'):
            if d['locality']=='urban':import urban_collapse as model
            else:import residential_collapse as model
            part=land.template(('collapse',p['id']),model.draw,p)
        else:part=lookup[p['library'],_packed(p)]
        if 'lot' not in p and (p.get('seismic_openings') or p.get('seismic_scars')):
            import seismic_envelope
            part=seismic_envelope.variant(part,p,d['seed'])
        if p.get('seismic_bays'):
            import seismic_homes
            part=seismic_homes.variant(part,p)
        if p.get('seismic_rows'):
            import seismic_rows
            part=seismic_rows.variant(part,p)
        if 'lot' in p:part=suburb.yards.fit_fence(part,p,d)
        if p.get('wind_damage') or floor_depth(p)>0.:
            import wind,wind_assets
            part=wind_assets.variant(part,p)
            if p.get('wind_damage'):
                d['sources'].extend(wind.fragments(p,part.get('wind_points',()),part.get('wind_roof'),
                                                 part.get('roof_origin'),part.get('roof_points',()),
                                                 part.get('envelope_points',()),part.get('wind_heavy',False),part))
        if p.get('fire_damage'):
            import fire_assets
            part=fire_assets.variant(part,p)
        if (d['disaster']=='earthquake' and p.get('asset_grade')==2
                and p['kind'] in ('terrace','apartments') and not p.get('collapse')):
            import suburb_multi
            part=suburb_multi.room_variant(part,p,d['seed'])
        if p.get('wall_impacts') or p.get('side_stop'):
            import urban_impacts
            part=urban_impacts.contact_variant(part,p)
        ob=land.place(part,*p['origin'],angle=p['yaw'])
        ob.name=p['id']+' '+p['kind']
        ob['id']=p['id']
        if p.get('wall_impacts'):ob['wall_contacts']=len(p['wall_impacts'])
        ob['asset_key']=p.get('variant_key',p['asset'])
        ob['source_asset']=_packed(p)
        if p.get('seismic_regions'):
            import seismic_regions
            for key,value in seismic_regions.metrics(p).items():
                ob[key]=value
        elif p.get('seismic_openings') or p.get('seismic_rows'):
            ob['quake_secondary_bays']=len(p.get('seismic_openings') or p['seismic_rows'])
        ob['collapsed']=bool(p.get('collapse'))
        ob['exposure']=p['hazard']['intensity']
        ob['grade']=p['grade']
        ob['asset_grade']=p['asset_grade']
        if 'frontage_depth_m' in p['hazard']:
            ob['frontage_depth_m']=p['hazard']['frontage_depth_m']
            ob['floor_depth_m']=floor_depth(p)
            ob['inundated']=ob['floor_depth_m']>0.
            ob['flood_power_off']=bool(part.get('flood_power_off',False))
        if p.get('fire_damage'):
            ob['burnout']=bool(p['fire_damage'].get('burnout'))
            if p['fire_damage'].get('region_model'):
                import fire_regions
                for key,value in fire_regions.metrics(part).items():ob[key]=value
                ob['fire_roof_scorched_m2']=part.get('fire_roof_scorched_m2',0.)
                # Preserve the local parent graph alongside the transformed
                # source coordinates for use outside Blender.
                sources=part.get('fire_region_sources',())
                if sources:
                    world=[]
                    X,Y,Z=p['origin']
                    c,t=cos(p['yaw']),sin(p['yaw'])
                    for i in range(0,len(sources),7):
                        x,y,z,nx,ny,h,vent=sources[i:i+7]
                        world.extend((X+c*x-t*y,Y+t*x+c*y,Z+z,c*nx-t*ny,t*nx+c*ny,h,vent))
                    ob['fire_region_sources']=world
                    ob['fire_region_parents']=list(part['fire_region_parents'])
                    ob['fire_region_grades']=list(part['fire_region_grades'])
            if 'transfer' in p['fire_damage']:
                ob['fire_transfer']=p['fire_damage']['transfer']
            if p['fire_damage'].get('spread_from'):
                ob['fire_spread_from']=p['fire_damage']['spread_from']
            ob['fire_panes']=part.get('fire_panes',0)
            ob['fire_scorched']=part.get('fire_scorched',0)
            ob['fire_roof_loss_m2']=part.get('fire_roof_loss_m2',0.)
            ob['fire_lights_off']=part.get('fire_lights_off',0)
            for key in ('fire_frame_changes','fire_consumed_parts','fire_lost_fittings'):
                ob[key]=part.get(key,0)
            if 'fire_focus' in part:
                x,y,z=part['fire_focus']
                nx,ny=part.get('fire_normal',(0,-1))
                X,Y,Z=p['origin']
                c,t=cos(p['yaw']),sin(p['yaw'])
                ob['fire_focus']=[X+c*x-t*y,Y+t*x+c*y,Z+z]
                if 'fire_vent' in part:ob['fire_vent']=list(ob['fire_focus'])
                ob['fire_normal']=[c*nx-t*ny,t*nx+c*ny]
        if p.get('wind_damage'):
            if p['wind_damage'].get('region_model'):
                import wind_regions
                for key,value in wind_regions.metrics(part).items():ob[key]=value
                for key in ('wind_wet_contents','wind_shard_floors'):
                    ob[key]=part.get(key,0)
            ob['wind_direction_rad']=p['wind_damage']['direction']
            ob['wind_lost_area_m2']=part.get('wind_lost_area',0.)
            ob['wind_panes']=part.get('wind_panes',0)
            ob['wind_roof']=part.get('wind_roof','')
            ob['wind_structure']=part.get('wind_structure','')
            ob['wind_open_bays']=part.get('wind_open_bays',0)
            ob['wind_displaced']=part.get('wind_displaced',0)
            ob['wind_lights_off']=part.get('wind_lights_off',0)
            ob['indoor_shards']=part.get('indoor_shards',0)
        if index%50==0 or index==len(d['buildings']):
            print(f"ASSEMBLED {index}/{len(d['buildings'])} buildings",flush=True)


def urban(d,path,surface):
    os.environ['CITY_DIR']=str(path.parent)
    import district_scene as city,urban_impacts,street_props,public_realm,alley_services
    geo.start('Pavement')
    if not surface:geo.box((0,0,-.272),(d['width'],d['depth'],.244),'tarmac')
    slots=defaultdict(dict)
    for b in d['buildings']:slots[b['block']][b['slot']]=b
    if min(d['width'],d['depth'])>=80:
        for r in d['roads']:
            v,g=r['variant'],r['uplift']
            fault_seed=(r.get('rupture') or {}).get('seed')
            land.place(land.template(('street',v,g,fault_seed),public_realm.strip,v,g,fault_seed),
                       r['x'],r['y'],0,r['angle'])
        for block in d['blocks']:
            key=block['id']
            if block['park']:
                with geo.frame((block['x'],block['y'],0)):
                    from park_design import sidewalk
                    sidewalk(60,60)
                    land.park(block['park'],60,60,block['design'],False)
                continue
            style=block['design']
            hit=d['disaster']=='earthquake' and any(o['asset_grade']==2 for o in slots[key].values())
            with geo.frame((block['x'],block['y'],0),(0,0,block['angle'])):
                land.place(land.template(('block',style,hit),city.standard_block,style,hit),0,0)
                alley_services.draw(block,slots[key],hit,surface)
                city.roadside(key,style)
                street_props.frontage(key,slots[key],hit)
    elif not surface:
        geo.box((0,0,-.078),(d['width'],d['depth'],.156),'park paving')
    geo.flush()
    geo.start('Secondary fragments')
    sizes={b['id']:b['width'] for b in d['buildings']}
    for s in d['sources']:
        if s['reach']>s['mesh_reach']:
            lip=4 if not s['face'] else 19-sizes[s['building']]*.5
            urban_impacts.runout(s.get('runout_seed',s['key']),s['x'],s['y'],s['angle'],s['mesh_reach']-.34,
                                  s['reach'],s['material'],lip,s.get('blocked_by'))
    geo.flush()
    walls=[dict(target=b['id'],**h) for b in d['buildings'] for h in b.get('wall_impacts',())]
    urban_impacts.apply(bpy.context.scene,[],path.with_suffix('.impacts.json'),d['sources'],walls)


def suburban(d,path,surface):
    geo.start('Ground and planting')
    botany.weather('common grass','#354625','#91a254',.136,47,.031)
    if not surface:d['_flat_ground'].mesh()
    for x,y,s,j in d['trees']:
        land.tree(x,y,j,s,-.144 if surface else d['_flat_ground'](x,y))
    for x,y,w,t,k in d['parks']:
        land.place(land.template(('park',k),land.park,k,w,t,3,False),x,y)
    geo.flush()
    lots=defaultdict(list)
    for b in d['buildings']:
        lots[b['lot']['road']].append(dict(b['lot'],pad_z=b['origin'][2]))
    geo.start('Intersections')
    suburb.junctions(d['roads'],d['width'],d['depth'])
    geo.flush()
    for r in d['roads']:
        geo.start('Road '+str(r['id']))
        suburb.roadwork(r,lots[r['id']],d['level'] if d['disaster']=='earthquake' else 0,d['sources'],surface.street if surface else None)
        geo.flush()



def assemble(d,path,root,materials=None,residential=None,people=None):
    # Never leak measured fragments or fitted shared boundaries into a
    # caller's saved recipe. A second assembly may use a different crop.
    d=dict(d,sources=[dict(s) for s in d['sources']],buildings=[dict(b) for b in d['buildings']])
    if d['disaster']=='fire' and d['level'] and 'fire_spread' not in d:
        # Old saved plans have grades but no vent recipe. Honor the old site
        # list and measure new vent positions against the selected packs.
        from wind import bounds
        active=[b for b in d['buildings'] if b['grade']]
        if active:
            focus=max(active,key=lambda b:b['hazard']['intensity'])
            d['fire_spread']=dict(ignition=focus['id'])
            for b in active:
                h=b['hazard']=dict(b['hazard'])
                h['spread_cost_m']=1.-h['intensity']
                x0,x1,y0,_=bounds(b)
                b['fire_damage']=dict(seed=f"fire/{d['seed']}/{b['id']}",strength=h['intensity'],
                                      direction=h['direction'],local_focus=[(x0+x1)*.5,y0])
    # setup() clears Blender's data blocks. Never reuse handles left by
    # another assembly or an interrupted run in the same Blender process.
    geo.cache.clear()
    geo.mats.clear()
    land.templates.clear()
    build.setup()
    land.init()
    fronts.init()
    finishes.building()
    scene=bpy.context.scene
    # The asset builder defaults to an intact earthquake scenario.
    # Scene plans own their condition and support integer seeds beyond
    # Blender's signed 32-bit custom-property limit.
    for k in ('schema','width','depth','level','layout','disaster','locality'):scene[k]=d[k]
    seed=d['seed']
    scene['seed']=seed if -(2**31)<=seed<2**31 else str(seed)
    scene['scenario']=d['level']
    scene['condition']=('intact','light','moderate','major')[d['level']]
    scene['damage_seed']=str(seed)
    scene['manifest']=path.name
    scene['source']='Procedural scene assembled from fixed asset collections'
    if 'terrain' in d:
        scene['terrain']=d['terrain']['profile']
        scene['terrain_seed']=str(d['terrain']['seed'])
    surface=None
    if d.get('terrain',{}).get('profile','flat')!='flat':
        import terrain,terrain_blender
        surface=terrain.Surface(d)
        for src in d['sources']:
            src['z']=surface(src['x'],src['y'])
    elif d['locality']=='suburban':
        from yard_ground import FlatGround
        d['_flat_ground']=FlatGround(d)
    print('ASSEMBLING',len(d['buildings']),'buildings on',d['locality'],'terrain',flush=True)
    collections(d,root)
    if d['locality']=='suburban':
        import suburb_fences
        import yard_damage
        suburb_fences.share_boundaries(d,scene,surface)
        yard_damage.prepare(d,scene,surface)
    cells=None
    if d.get('fire_spread'):
        import fire_ground
        if 'model' in d['fire_spread']:scene['fire_spread_model']=d['fire_spread']['model']
        d['_fire_ground']=fire_ground.prepare(d,surface)
    if d.get('fire_spread') and d['locality']=='suburban':
        import fire_trees
        # Resolve actual window positions before exposing shared yard edges.
        cells=fire_trees._sources(d)
        def heat(x,y,z):
            hit=fire_trees._incident(cells,x,y,z)
            return min(1.,hit[0]) if hit else 0.
        sites={b['id']:b for b in d['buildings']}
        for obj in list(scene.objects):
            if obj.get('asset_key'):
                site=sites[obj['id']]
                part=suburb.yards.burn_fence(obj.instance_collection,site,heat,surface)
                obj.instance_collection=part
    if d.get('wind_model'):
        import wind
        if d['locality']=='suburban':yard_damage.shed_sources(d,scene,surface)
        wind.transport(d,surface)
        if d['locality']=='suburban':wind.private_yards(d,scene)
        if 'wind_heading_deg' in d:scene['wind_heading_deg']=d['wind_heading_deg']
        scene['wind_landings']=sum('landing' in src for src in d['sources'])
        scene['wind_off_lot']=sum(src.get('off_lot',False) for src in d['sources'])
    import refresh_vehicles
    refresh_vehicles.refresh()
    if d['disaster']=='earthquake' and d['locality']=='urban' and d['level']:
        import refresh_markets
        scene['market_rooms']=refresh_markets.refresh()
    print('ASSEMBLING roads and street furniture',flush=True)
    (urban if d['locality']=='urban' else suburban)(d,path,surface)
    if surface:
        print('FITTING buildings and roads to terrain',flush=True)
        terrain_blender.fit(d,surface,path)
        if d['locality']=='urban':
            report=path.with_suffix('.impacts.json')
            records=json.loads(report.read_text())
            heights={ob['target_id']:ob.location.z for ob in scene.objects if ob.get('target_id')}
            for target in records['targets']:target['z']=heights[target['id']]
            report.write_text(json.dumps(records,separators=(',',':')))
    if d.get('wind_model'):
        print('MEASURED',len(d['sources']),'wind debris sources',flush=True)
        import wind_trees
        wind_trees.apply(d,surface)
        scene['wind_panes']=sum(o.get('wind_panes',0) for o in scene.objects)
        scene['wind_roofs']=sum(bool(o.get('wind_roof')) for o in scene.objects)
        if d['disaster']=='hurricane':
            import flood_buildings
            scene['flooded_sites']=sum(bool(o.get('inundated')) for o in scene.objects)
            if scene['flooded_sites'] and not d.get('wind_region_model'):flood_buildings.apply(d,scene)
        if d.get('wind_region_model'):
            import wind_regions
            scene['wind_region_model']=d['wind_region_model']
            scene['wind_structure_sites']=sum(bool(o.get('wind_structure')) for o in scene.objects if o.get('asset_key'))
            for key in wind_regions.REGION_FIELDS:
                scene[key]=sum(o.get(key,0) for o in scene.objects if o.get('asset_key'))
            print('WIND REGIONS', {k:scene[k] for k in wind_regions.REGION_FIELDS},flush=True)
    if d.get('fire_spread'):
        import fire_trees
        fire_trees.apply(d,surface)
    if d['disaster']=='earthquake' and d['locality']=='urban':
        import seismic_trees
        seismic_trees.apply(d,surface)
    import prop_exposure,public_damage
    incident=ash=None
    if d.get('fire_spread'):
        if cells is None:cells=fire_trees._sources(d)
        def incident(x,y,z):return fire_trees._incident(cells,x,y,z)
        def ash(x,y):return fire_trees.pool_ash(cells,x,y)
    assess=prop_exposure.Exposure(d,incident,ash)
    if d['locality']=='suburban':
        yard_damage.apply(d,scene,assess)
    if d['level']:public_damage.apply(d,scene,assess)
    if d['locality']=='suburban':suburb.export_contacts(path,scene,d['sources'])
    if cells is not None and d.get('population',{}).get('model')=='disasterworld.empty-benchmark/1':
        # Retain the actual ground spread before the yard casualties changed the
        # fuel map. The benchmark search reopens this static world later.
        record=path.with_suffix('.impacts.json')
        report=json.loads(record.read_text())
        front=cells['front']
        report['fire_ground']=dict(values=[[i,j,*v] for (i,j),v in front.values.items()],
                                    fuel=[[i,j,r] for (i,j),r in front.fuels.rects.items()])
        record.write_text(json.dumps(report,separators=(',',':'),allow_nan=False))
    print('FINISHING damage and surface materials',flush=True)
    if d.get('seismic_bay_model') or d.get('seismic_homes_model'):
        extra=[ob for ob in scene.objects if 'quake_secondary_bays' in ob]
        scene['quake_secondary_sites']=sum(ob['quake_secondary_bays']>0 for ob in extra)
        scene['quake_secondary_bays']=sum(ob['quake_secondary_bays'] for ob in extra)
        if d.get('seismic_region_model'):
            import seismic_regions
            scene['quake_region_sites']=len(extra)
            for key in seismic_regions.REGION_FIELDS:
                scene[key]=sum(ob[key] for ob in extra)
    if d.get('seismic_bay_model')==1:
        import seismic_fallout
        seismic_fallout.scatter(d,surface)
    hazard_effects.apply(d,surface)
    if d.get('fire_region_model'):
        import fire_regions
        scene['fire_region_model']=d['fire_region_model']
        for key in fire_regions.REGION_FIELDS:
            scene[key]=sum(o.get(key,0) for o in scene.objects if o.get('asset_key'))
        print('FIRE REGIONS',{k:scene[k] for k in fire_regions.REGION_FIELDS},flush=True)
    if d.get('wind_region_model') and 'stormwater' in d:
        import flood_buildings
        flood_buildings.apply(d,scene)
    if d.get('seismic_homes_model')==1:
        import seismic_homes
        seismic_homes.scatter(d)
    if 'stormwater' in d:
        scene['max_street_water_m']=d['stormwater']['max_depth_m']
        scene['max_floor_water_m']=max((o.get('floor_depth_m',0.) for o in scene.objects),default=0.)
        scene['flood_model']=d['stormwater'].get('model',1)
        scene['static_water_meshes']=sum(bool(o.get('static_flood_water')) for o in scene.objects)
        scene['water_surfaces']=len(d['stormwater']['surfaces'])
    import surface_finish
    surface_finish.apply(d)
    if d.get('fire_spread'):
        fire_trees.grass(d)
    if 'stormwater' in d:
        import stormwater
        stormwater.wet_pavement()
    if d['disaster']=='earthquake':
        scene['wall_contacts']=sum(len(b.get('wall_impacts',())) for b in d['buildings'])
        if 'collapse_rate' in d:scene['collapse_rate']=float(d['collapse_rate'])
    scene['total_losses']=sum(bool(b.get('collapse')) for b in d['buildings'])
    if d.get('appearance')=='auto':
        print('APPLYING available furniture and materials',flush=True)
        from appearance import furnish, nvidia_trial
        materials = materials or root/'vendor/Materials'
        residential = residential or root/'vendor/Assets/ArchVis/Residential'
        scene['furniture_objects'] = furnish.apply(residential,seed)
        mapped = nvidia_trial.apply(materials) if materials.is_dir() else {}
        scene['nvidia_finishes'] = len(mapped)
        print('APPEARANCE',len(mapped),'finishes,',scene['furniture_objects'],'furnishings',flush=True)
    # Fragment geometry is independent of the population seed and cap.
    if any(b.get('collapse') for b in d['buildings']):
        import collapse_voids
        collapse_voids.apply(d,surface or d.get('_flat_ground'))
    if 'population' in d:
        from survivors import custom
        if d['population']['model'] not in (custom.MODEL,custom.BASE):
            raise ValueError('Use world.py --from-plan for a legacy plan or saved benchmark cast.')
        from survivors.custom_blender import populate
        populate(d,path,people or root/'people',surface or d.get('_flat_ground'),incident)
    size=max(d['width'],d['depth'])
    build.cameras=bpy.data.collections.new('Views')
    scene.collection.children.link(build.cameras)
    scene.camera=build.camera('Survey',(.29*size,-.84*size,.93*size),(0,0,0),ortho=1.29*size)
    scene.camera.data.clip_end=size*5+250
    if d['buildings']:
        b=max(d['buildings'],key=lambda b:(bool(b.get('collapse')),b['hazard']['intensity']))
        if b.get('collapse'):
            x,y,z=b['origin']
            c,a=cos(b['yaw']),sin(b['yaw'])
            house='lot' in b
            eye=(-14,-18,9) if house else (-17,-33,14)
            aim=(0,b['lot']['setback']+5,2) if house else (0,0,3.2)
            def local(pt):
                u,v,w=pt
                return x+c*u-a*v,y+a*u+c*v,z+w
            build.camera('Collapse',local(eye),local(aim),32)
        x,y,t=b['x'],b['y'],b['yaw']
        z=b['origin'][2]
        eye=surface(x+18*sin(t)-6*cos(t),y-18*cos(t)-6*sin(t)) if surface else 0
        view=None
        if d.get('wind_model'):
            import wind
            view=wind.inspection_view(d,{o['id']:o for o in scene.objects if o.get('asset_key')})
            overview=wind.debris_view(d)
            if overview:
                site,eye_debris,focus=overview
                build.camera('Wind path',eye_debris,focus,29)['source_site']=site
        if d.get('fire_spread'):
            # Tiled or cropped plans can omit the original ignition.
            ob=next((o for o in scene.objects if o.get('id')==d['fire_spread']['ignition']),None)
            if ob is not None and 'fire_focus' in ob:
                X,Y,Z=ob['fire_focus']
                u,v=ob['fire_normal']
                view=((X+15*u+5*v,Y+15*v-5*u,Z+2.1),(X,Y,Z+1.3))
        if view:build.camera('Impact',*view,32)
        else:build.camera('Impact',(x+18*sin(t)-6*cos(t),y-18*cos(t)-6*sin(t),4.8+eye),(x,y,2.7+z),23)
    for area in bpy.context.screen.areas if bpy.context.screen else ():
        if area.type=='VIEW_3D':
            v=area.spaces.active
            v.shading.color_type='MATERIAL'
            v.overlay.show_overlays=False
            v.region_3d.view_distance=size
            v.region_3d.view_rotation=Vector((-.4,1,-1.2)).to_track_quat('-Z','Y')
    dest=path.with_suffix('.blend')
    print('SAVING',dest.name,flush=True)
    bpy.ops.wm.save_as_mainfile(filepath=str(dest),compress=True)
    print('REOPENING for geometry checks',flush=True)
    bpy.ops.wm.open_mainfile(filepath=str(dest))
    placed={o['id']:o for o in bpy.context.scene.objects if o.get('asset_key')}
    humans=[o for o in bpy.context.scene.objects if o.get('survivor_id')]
    assert len(humans)==bpy.context.scene.get('survivor_count',0)
    assert all(o.children and all(m.type=='MESH' and m.data.vertices for m in o.children) for o in humans)
    assert len(placed)==len(d['buildings']) and not bpy.data.libraries
    for b in d['buildings']:
        ob=placed[b['id']]
        assert ob['asset_key']==b.get('variant_key',b['asset']) and ob.instance_collection.objects
        if b.get('seismic_regions'):
            import seismic_regions
            assert ob['source_asset']==_packed(b)
            assert all(ob.get(k)==v for k,v in seismic_regions.metrics(b).items())
        if d.get('seismic_glazing_model')==1:
            panes=ob.instance_collection.get('quake_failed_glazing',())
            assert len(panes)==7*ob.get('quake_panes',0)
            if panes:
                assert b['asset_grade'] and not b.get('collapse')
                assert ob['quake_sides']==len({(panes[i+3],panes[i+4]) for i in range(0,len(panes),7)})
        if b.get('fire_damage'):
            if b['fire_damage'].get('region_model'):
                import fire_regions
                counts=fire_regions.metrics(ob.instance_collection)
                assert all(ob.get(k)==v for k,v in counts.items()),b['id']
            if not ob.get('fire_scorched'):print('No burnable opening',b['id'],b['asset'])
            assert ('fire_vent' in ob)==(ob['fire_panes']>0)
        if b.get('wind_damage'):
            if b['wind_damage'].get('region_model'):
                import wind_regions
                counts=wind_regions.metrics(ob.instance_collection)
                assert all(ob.get(k)==v for k,v in counts.items()),b['id']
            if not (ob.get('wind_panes') or ob.get('wind_roof')):
                print('No exposed glazing or roof edge',b['id'],b['asset'])
        if b.get('wall_impacts'):
            assert ob['wall_contacts']==len(b['wall_impacts'])
            assert any(o.name.startswith('L01 sides') and o.instance_collection.name.startswith("Shared ('wall'")
                       for o in ob.instance_collection.objects)
        assert (ob.location-Vector(b['origin'])).length<.01
    assert not any(o.is_missing or o.type=='FONT' for o in bpy.data.objects)
    print('VERIFIED',dest.name,len(placed),'parcels')


if __name__=='__main__':
    src,root,*extras=sys.argv[sys.argv.index('--')+1:]
    src,root=Path(src),Path(root)
    assemble(json.loads(src.read_text()),src,root,*(Path(p) if p else None for p in extras))
