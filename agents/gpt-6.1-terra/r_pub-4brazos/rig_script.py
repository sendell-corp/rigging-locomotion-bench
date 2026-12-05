import bpy
from collections import defaultdict
from mathutils import Vector

# The source is authored in glTF coordinates. Blender's importer converts it to
# X right, Y back, Z up; all landmarks below are in that imported space.
bpy.ops.object.select_all(action='SELECT')
bpy.ops.object.delete(use_global=False)
bpy.ops.import_scene.gltf(filepath='malla.glb')
meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
arm_data = bpy.data.armatures.new('Esqueleto')
rig = bpy.data.objects.new('Esqueleto', arm_data)
bpy.context.collection.objects.link(rig)
bpy.context.view_layer.objects.active = rig
rig.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')

def bone(name, head, tail, parent=None, connected=False):
    b = arm_data.edit_bones.new(name)
    b.head, b.tail = head, tail
    if parent:
        b.parent = arm_data.edit_bones[parent]
        b.use_connect = connected
    return b

bone('pelvis', (0, .02, .84), (0, .02, 1.00))
bone('columna', (0, .02, 1.00), (0, .02, 1.20), 'pelvis', True)
bone('pecho', (0, .02, 1.20), (0, .04, 1.48), 'columna', True)
bone('cuello', (0, .04, 1.48), (0, .02, 1.60), 'pecho', True)
bone('cabeza', (0, .02, 1.60), (0, .02, 1.77), 'cuello', True)
for sign, side in [(1,'L'),(-1,'R')]:
    def p(x,y,z): return (sign*x,y,z)
    bone('muslo.'+side, p(.095,.02,.87), p(.095,.025,.50), 'pelvis')
    bone('pierna.'+side, p(.095,.025,.50), p(.092,.06,.105), 'muslo.'+side, True)
    bone('pie.'+side, p(.092,.06,.105), p(.095,-.115,.045), 'pierna.'+side, True)
    for level, shift, z, parent in [('sup',0,1.41,'pecho'),('inf',-.04,1.11,'columna')]:
        suffix = '.'+level+'.'+side
        bone('hombro'+suffix, p(.10,.055,z+.025), p(.25+shift,.085,z), parent)
        bone('brazo'+suffix, p(.25+shift,.085,z), p(.46+shift,.09,z), 'hombro'+suffix, True)
        bone('antebrazo'+suffix, p(.46+shift,.09,z), p(.73+shift,.08,z), 'brazo'+suffix, True)
        bone('mano'+suffix, p(.73+shift,.08,z), p(.82+shift,.08,z), 'antebrazo'+suffix, True)
        for i,y in enumerate([.0535,.0815,.103,.1285],1):
            offset = [0.0, .003, -.006, -.014][i-1]
            xs = [x+offset for x in (.817,.869,.904,.948)]
            for j in range(3):
                bone('dedo%d_%d%s'%(i,j+1,suffix), p(xs[j]+shift,y,z), p(xs[j+1]+shift,y,z), ('mano'+suffix if j==0 else 'dedo%d_%d%s'%(i,j,suffix)), j>0)
        thumb = [(.77,.055,z-.004),(.797,.030,z-.038),(.833,.011,z-.058),(.853,.005,z-.069)]
        for j in range(3):
            a,b=thumb[j],thumb[j+1]
            bone('pulgar%d%s'%(j+1,suffix),p(a[0]+shift,a[1],a[2]),p(b[0]+shift,b[1],b[2]), ('mano'+suffix if j==0 else 'pulgar%d%s'%(j,suffix)),j>0)
bpy.ops.object.mode_set(mode='OBJECT')

def blend(value, boundary, width, first, second):
    t=max(0.0,min(1.0,(value-boundary+width)/(2*width)))
    t=t*t*(3-2*t)
    return {first:1-t, second:t}

def torso(z):
    # Narrow transition zones preserve the mannequin's individual shells.
    for h, w, a, b in [(1.00,.045,'pelvis','columna'),(1.20,.045,'columna','pecho'),(1.52,.035,'pecho','cuello'),(1.60,.035,'cuello','cabeza')]:
        if z < h-w: return {a:1.0}
        if z < h+w: return blend(z,h,w,a,b)
    return {'cabeza':1.0}

def weights(center, size, extents, v):
    x,y,z=center; ax=abs(x); side='L' if x >= 0 else 'R'
    # Identify entire pieces before applying weights; this prevents adjacent
    # arm shells, torso and legs from influencing each other.
    if ax > .14 and 1.0 < z < 1.51:
        level='sup' if z > 1.26 else 'inf'
        shift=0 if level=='sup' else -.04
        suffix='.'+level+'.'+side
        u=ax-shift
        if size in (167,44,34) and u > .77 and z < (1.39 if level=='sup' else 1.09) and y < .045:
            if size == 34: return blend(u,.8168,.008,'pulgar1'+suffix,'pulgar2'+suffix)
            j=1 if u < .816 else (2 if u < .84 else 3)
            return {'pulgar%d%s'%(j,suffix):1.0}
        if size in (167,44,34) and u > .815 and y >= .035:
            finger=min(range(4), key=lambda i: abs(y-[.0535,.0815,.103,.1285][i]))+1
            u -= [0.0,.003,-.006,-.014][finger-1]
            n=lambda j: 'dedo%d_%d%s'%(finger,j,suffix)
            if size == 34:
                joint=1 if u < .887 else 2
                return blend(u,.869 if joint == 1 else .904,.008,n(joint),n(joint+1))
            j=1 if u < .869 else (2 if u < .904 else 3)
            return {n(j):1.0}
        if u < .25: return {'hombro'+suffix:1.0}
        if u < .42: return {'brazo'+suffix:1.0}
        if u < .50: return blend(u,.46,.035,'brazo'+suffix,'antebrazo'+suffix)
        if u < .70: return {'antebrazo'+suffix:1.0}
        if u < .76: return blend(u,.73,.03,'antebrazo'+suffix,'mano'+suffix)
        return {'mano'+suffix:1.0}
    if ax > .025 and z < .99:
        if z > .55: return {'muslo.'+side:1.0}
        if z > .45: return blend(z,.50,.05,'pierna.'+side,'muslo.'+side)
        if z > .13: return {'pierna.'+side:1.0}
        if z > .08: return blend(z,.105,.025,'pie.'+side,'pierna.'+side)
        return {'pie.'+side:1.0}
    # Long continuous surfaces receive per-vertex gradients; individual
    # armour-like rings are weighted together to avoid shearing a rigid shell.
    return torso(v.z if size >= 300 or (ax < .08 and z > 1.45) else z)

for obj in meshes:
    mesh=obj.data
    # Build connected surface islands without changing vertices or topology.
    parent=list(range(len(mesh.vertices)))
    def find(a):
        while parent[a]!=a:
            parent[a]=parent[parent[a]]; a=parent[a]
        return a
    for e in mesh.edges:
        a,b=(find(i) for i in e.vertices)
        if a!=b: parent[a]=b
    islands=defaultdict(list)
    for vert in mesh.vertices: islands[find(vert.index)].append(vert.index)
    groups={b.name:obj.vertex_groups.new(name=b.name) for b in arm_data.bones}
    for ids in islands.values():
        points=[obj.matrix_world @ mesh.vertices[i].co for i in ids]
        center=sum(points,Vector())/len(points)
        extents=tuple((min(v[k] for v in points),max(v[k] for v in points)) for k in range(3))
        for idx,co in zip(ids,points):
            ws=weights(center,len(ids),extents,co)
            ws={n:w for n,w in ws.items() if w>1e-8}
            total=sum(ws.values())
            for name,w in ws.items(): groups[name].add([idx],w/total,'REPLACE')
    mod=obj.modifiers.new('Piel','ARMATURE')
    mod.object=rig
    obj.parent=rig

bpy.ops.object.select_all(action='DESELECT')
rig.select_set(True)
for obj in meshes: obj.select_set(True)
bpy.context.view_layer.objects.active=rig
bpy.ops.export_scene.gltf(filepath='rig.glb', export_format='GLB', use_selection=True, export_animations=False, export_skins=True, export_apply=False)
print('RIG OK', len(arm_data.bones), 'bones')
