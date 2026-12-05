import bpy, math, os
from mathutils import Vector

# The reference coordinates below are in the original glTF space (Y up, Z forward).
HERE = os.path.dirname(os.path.abspath(__file__))
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.import_scene.gltf(filepath=os.path.join(HERE, 'malla.glb'))
meshes = [o for o in bpy.context.scene.objects if o.type == 'MESH']
arm_data = bpy.data.armatures.new('HumanoidSkeleton')
arm = bpy.data.objects.new('HumanoidRig', arm_data)
bpy.context.collection.objects.link(arm)
bpy.context.view_layer.objects.active = arm
arm.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')

def B(p):
    x, y, z = p
    return (x, -z, y)

def bone(name, a, b, parent=None):
    e = arm_data.edit_bones.new(name)
    e.head, e.tail = B(a), B(b)
    if parent:
        e.parent = arm_data.edit_bones[parent]
    return e

bone('pelvis', (0,.90,-.025), (0,1.045,-.025))
bone('spine', (0,1.045,-.025), (0,1.205,-.02), 'pelvis')
bone('chest', (0,1.205,-.02), (0,1.475,-.035), 'spine')
bone('neck', (0,1.475,-.035), (0,1.605,-.03), 'chest')
bone('head', (0,1.605,-.03), (0,1.78,-.03), 'neck')
fingers = [('index',.847,.886,.922,.954,-.054), ('middle',.851,.889,.925,.957,-.082),
           ('ring',.844,.882,.918,.949,-.103), ('little',.837,.871,.903,.932,-.129)]
for side, s in [('L',1), ('R',-1)]:
    def p(x,y,z): return (s*x,y,z)
    def n(part): return part+'.'+side
    bone(n('clavicle'), p(.06,1.455,-.04), p(.245,1.42,-.085), 'chest')
    bone(n('upper_arm'), p(.245,1.42,-.085), p(.463,1.408,-.089), n('clavicle'))
    bone(n('forearm'), p(.463,1.408,-.089), p(.729,1.406,-.075), n('upper_arm'))
    bone(n('hand'), p(.729,1.406,-.075), p(.84,1.41,-.085), n('forearm'))
    for name, x1,x2,x3,x4,z in fingers:
        for i,(xa,xb) in enumerate(zip((x1,x2,x3),(x2,x3,x4)),1):
            bone(n(name+str(i)), p(xa,1.411,z), p(xb,1.411,z), n('hand') if i==1 else n(name+str(i-1)))
    bone(n('thumb1'), p(.799,1.372,-.030), p(.834,1.352,-.011), n('hand'))
    bone(n('thumb2'), p(.834,1.352,-.011), p(.861,1.339,0), n('thumb1'))
    bone(n('thigh'), p(.09,.925,-.025), p(.093,.505,-.014), 'pelvis')
    bone(n('shin'), p(.093,.505,-.014), p(.085,.112,-.065), n('thigh'))
    bone(n('foot'), p(.085,.112,-.065), p(.09,.045,.125), n('shin'))
bpy.ops.object.mode_set(mode='OBJECT')

def smooth(a,b,x):
    t = max(0., min(1., (x-a)/(b-a)))
    return t*t*(3-2*t)

def chain(x, sections, width):
    # Each section is (joint coordinate, next bone). Start with the first bone.
    w = {sections[0][1]:1.}
    for threshold, name in sections[1:]:
        t = smooth(threshold-width, threshold+width, x)
        if t:
            w = {k:v*(1-t) for k,v in w.items()}
            w[name] = w.get(name,0) + t
    return w

def mix(a,b,t):
    out = {k:v*(1-t) for k,v in a.items()}
    for k,v in b.items(): out[k] = out.get(k,0)+v*t
    return out

def weights(x,y,z):
    ax=abs(x); side='L' if x>=0 else 'R'
    def names(w): return {k+'.'+side:v for k,v in w.items()}
    torso=chain(y,[(0,'pelvis'),(1.045,'spine'),(1.205,'chest'),(1.525,'neck'),(1.605,'head')], .035)
    # Smooth the pelvis/upper leg junction; the legs themselves stay on their own side.
    leg=names(chain(y,[(0,'foot'),(.11,'shin'),(.505,'thigh')], .025))
    leg_amount=(1-smooth(.87,.965,y)) * (1-smooth(.75,.83,y)*(1-smooth(.025,.09,ax)))
    body=mix(torso,leg,leg_amount)
    # The arm lies clear of the body in this T pose.
    armw=chain(ax,[(0,'clavicle'),(.245,'upper_arm'),(.463,'forearm'),(.729,'hand')], .018)
    # Each finger is selected in the palm's depth direction, then blended only at its joints.
    if ax>.78:
        if y < 1.385 and z > -.055:
            finger=chain(ax,[(0,'hand'),(.799,'thumb1'),(.834,'thumb2')], .007)
        else:
            name,x1,x2,x3,x4,fz=min(fingers, key=lambda f: abs(z-f[5]))
            finger=chain(ax,[(0,'hand'),(x1,name+'1'),(x2,name+'2'),(x3,name+'3')], .006)
        armw=mix(armw, finger, smooth(.78,.815,ax))
    armw=names(armw)
    arm_amount=smooth(.18,.245,ax)*smooth(1.25,1.34,y)
    return mix(body,armw,arm_amount)

for obj in meshes:
    # Work in world space; the imported vertex positions and transforms are left unchanged.
    groups={b.name:obj.vertex_groups.new(name=b.name) for b in arm_data.bones}
    for v in obj.data.vertices:
        q=obj.matrix_world @ v.co
        x,y,z=q.x,q.z,-q.y
        w=weights(x,y,z)
        w=sorted(((k,v) for k,v in w.items() if v>1.e-7),key=lambda item:-item[1])[:4]
        total=sum(v for _,v in w)
        for name,value in w:
            groups[name].add([v.index],value/total,'REPLACE')
    mod=obj.modifiers.new('Skin','ARMATURE'); mod.object=arm
    obj.parent=arm
    # Preserve the imported object transform, including glTF's original orientation.
    obj.matrix_parent_inverse=arm.matrix_world.inverted()

bpy.ops.object.select_all(action='DESELECT')
arm.select_set(True)
for obj in meshes: obj.select_set(True)
bpy.context.view_layer.objects.active=arm
bpy.ops.export_scene.gltf(filepath=os.path.join(HERE,'rig.glb'), export_format='GLB',
                          use_selection=True, export_skins=True, export_animations=False)
print('RIG OK:',len(arm_data.bones),'bones;',sum(len(o.data.vertices) for o in meshes),'vertices')
