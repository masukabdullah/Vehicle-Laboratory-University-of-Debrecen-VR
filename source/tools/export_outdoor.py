# Export the Jarmulabor outdoor site and an optimised ArduDrone QUAD (Source One V6 build) to glTF for the WebXR app.
# usage: python3 export_outdoor.py SITE.blend DRONE.blend OUTDIR
import bpy, sys, json, os, math, bmesh
from mathutils import Vector, Matrix
site, drone, out = sys.argv[-3:]
os.makedirs(out, exist_ok=True)

def tris(objs):
    return sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in objs if o.type == 'MESH')

def visible(o):
    return not o.hide_get() and not o.hide_render and o.visible_get()

report = {}
# ------------------------------------------------------------------ site
bpy.ops.wm.open_mainfile(filepath=site)
meshes = [o for o in bpy.data.objects if o.type == 'MESH' and visible(o)]
# glTF cannot carry the procedural (noise) colour nodes: bake each such material to its flat viewport colour
for m in bpy.data.materials:
    b = next((n for n in m.node_tree.nodes if n.type == 'BSDF_PRINCIPLED'), None) if m.node_tree else None
    if not b: continue
    inp = b.inputs['Base Color']
    if inp.is_linked and inp.links[0].from_node.type != 'TEX_IMAGE':
        for l in list(inp.links): m.node_tree.links.remove(l)
        inp.default_value = tuple(m.diffuse_color)
    for k in ('Roughness', 'Normal'):
        if b.inputs[k].is_linked:
            for l in list(b.inputs[k].links): m.node_tree.links.remove(l)
info = []
for o in meshes:
    bb = [o.matrix_world @ Vector(c) for c in o.bound_box]
    mn = [min(v[i] for v in bb) for i in range(3)]; mx = [max(v[i] for v in bb) for i in range(3)]
    coll = o.users_collection[0].name if o.users_collection else ''
    info.append({'name': o.name, 'collection': coll, 'tris': tris([o]), 'min_enu': mn, 'max_enu': mx})
bpy.ops.object.select_all(action='DESELECT')
for o in meshes: o.select_set(True)
bpy.ops.export_scene.gltf(filepath=os.path.join(out, 'jarmulabor_site.glb'), use_selection=True, export_format='GLB',
                          export_apply=True, export_yup=True, export_cameras=False, export_lights=False)
report['site'] = {'objects': len(meshes), 'tris': tris(meshes),
                  'collections': sorted({i['collection'] for i in info}),
                  'extent_enu_m': {'min': [min(i['min_enu'][k] for i in info) for k in range(3)],
                                   'max': [max(i['max_enu'][k] for i in info) for k in range(3)]}}
json.dump(info, open(os.path.join(out, 'site_objects.json'), 'w'), indent=1)

# ------------------------------------------------------------------ drone
bpy.ops.wm.open_mainfile(filepath=drone)
vis = [o for o in bpy.data.objects if o.type == 'MESH' and visible(o)]
report['drone_source'] = {'objects': len(vis), 'tris': tris(vis)}
props = {k: [] for k in ('M1', 'M2', 'M3', 'M4')}
body = []
for o in vis:
    n = o.name
    if ('Prop' in n and ('Gemfan' in n or 'hub marks' in n or 'nut' in n)):
        for k in props:
            if f'[{k}]' in n or f'Prop {k} ' in n: props[k].append(o)
    else:
        bb = [o.matrix_world @ Vector(c) for c in o.bound_box]
        if max((max(v[i] for v in bb) - min(v[i] for v in bb)) for i in range(3)) > 0.6:
            report.setdefault('drone_skipped', []).append(o.name); continue   # ground plane / backdrop
        body.append(o)
# motor axis = location of the prop empties
axes = {}
for k in props:
    e = next((o for o in bpy.data.objects if o.type == 'EMPTY' and o.name.startswith(f'Prop {k} 51433')), None)
    axes[k] = e.matrix_world.translation.copy() if e else sum((o.matrix_world.translation for o in props[k]), Vector()) / len(props[k])

# simplify materials: one material per (rounded) base colour, keeps draw calls low
cache = {}
def simple_mat(m):
    col, rough, metal, alpha = (0.5, 0.5, 0.5, 1), 0.6, 0.0, 1.0
    if m and m.use_nodes:
        b = next((nd for nd in m.node_tree.nodes if nd.type == 'BSDF_PRINCIPLED'), None)
        if b:
            col = tuple(b.inputs['Base Color'].default_value); rough = b.inputs['Roughness'].default_value
            metal = b.inputs['Metallic'].default_value; alpha = b.inputs['Alpha'].default_value
    elif m:
        col = tuple(m.diffuse_color)
    key = tuple(round(c * 8) for c in col[:3]) + (round(metal), round(alpha * 2))
    if key not in cache:
        nm = bpy.data.materials.new(f'dr_{len(cache)}'); nm.use_nodes = True
        b = nm.node_tree.nodes['Principled BSDF']
        b.inputs['Base Color'].default_value = (*col[:3], 1); b.inputs['Roughness'].default_value = rough
        b.inputs['Metallic'].default_value = metal; b.inputs['Alpha'].default_value = alpha
        if alpha < 0.99: nm.surface_render_method = 'BLENDED'
        cache[key] = nm
    return cache[key]

def merge(objs, name, ratio, origin):
    copies = []
    for o in objs:
        me = o.data.copy()
        me.transform(o.matrix_world)
        for i, m in enumerate(me.materials): me.materials[i] = simple_mat(m)
        c = bpy.data.objects.new(o.name + '_c', me); bpy.context.scene.collection.objects.link(c); copies.append(c)
    bpy.ops.object.select_all(action='DESELECT')
    for c in copies: c.select_set(True)
    bpy.context.view_layer.objects.active = copies[0]
    bpy.ops.object.join()
    j = bpy.context.view_layer.objects.active; j.name = name
    j.data.transform(Matrix.Translation(-origin)); j.location = origin
    # remove duplicate material slots
    bpy.ops.object.mode_set(mode='OBJECT')
    if ratio < 1:
        md = j.modifiers.new('dec', 'DECIMATE'); md.ratio = ratio
        bpy.ops.object.modifier_apply(modifier='dec')
    return j

centre = Vector((0, 0, 0))
bj = merge(body, 'ArduDrone_body', 1.0, centre)
t0 = tris([bj]); target = 60000
if t0 > target:
    md = bj.modifiers.new('dec', 'DECIMATE'); md.ratio = target / t0
    bpy.context.view_layer.objects.active = bj; bpy.ops.object.modifier_apply(modifier='dec')
pj = []
for k in props:
    p = merge(props[k], f'prop_{k}', 0.15, axes[k]); pj.append(p)
newset = [bj] + pj
# drop everything else, parent props to body
for o in list(bpy.data.objects):
    if o not in newset: bpy.data.objects.remove(o, do_unlink=True)
for p in pj:
    p.parent = bj; p.matrix_parent_inverse = bj.matrix_world.inverted()
bb = [Vector(c) for c in bj.bound_box]
report['drone_export'] = {'body_tris': tris([bj]), 'prop_tris': tris(pj), 'materials': len(cache),
                          'body_size_mm': [round((max(v[i] for v in bb) - min(v[i] for v in bb)) * 1000, 1) for i in range(3)],
                          'motor_axes_mm': {k: [round(x * 1000, 1) for x in v] for k, v in axes.items()}}
bpy.ops.object.select_all(action='SELECT')
bpy.ops.export_scene.gltf(filepath=os.path.join(out, 'ardudrone_quad_v6_lod.glb'), export_format='GLB', export_yup=True,
                          use_selection=False, export_cameras=False, export_lights=False)
json.dump(report, open(os.path.join(out, 'export_report.json'), 'w'), indent=1)
print(json.dumps(report, indent=1))
