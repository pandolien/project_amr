# Export the female assassin to web/assassin_female.glb (three.js).
# Works on the open assassin_female.blend in memory only; the caller reverts the file afterwards.
import bpy, math, os
from mathutils import Quaternion

OUT = r"D:\brendercode\작업\game2_blender\web\assassin_female.glb"
os.makedirs(os.path.dirname(OUT), exist_ok=True)

rig = bpy.data.objects["AF_Rig"]
root = bpy.data.collections["AssassinF_Rigged"]

# ---------------------------------------------------------------- what goes in
def group_of(o):
    cols = {c.name for c in o.users_collection}
    if "Gear" in cols: return "Gear"
    if "Hood" in cols: return "Hood"
    if "Underwear" in cols: return "Underwear"
    if o.name == "AFS_Hair": return "Hair"
    return "Body"
objs = [o for o in root.all_objects]
# make everything exportable (visible) in memory
vl = bpy.context.view_layer
def walk(lc):
    yield lc
    for c in lc.children:
        yield from walk(c)
for lc in walk(vl.layer_collection):
    if lc.collection.name in ("AssassinF_Rigged", "Gear", "Hood", "Underwear"):
        lc.exclude = False; lc.hide_viewport = False
        lc.collection.hide_viewport = False; lc.collection.hide_render = False
for o in objs:
    o.hide_set(False); o.hide_viewport = False; o.hide_render = False
    if o.type == 'MESH':
        o["group"] = group_of(o)
# drop empty pieces (the old rigid joint objects that now hold nothing)
export_objs = [o for o in objs if o.type == 'ARMATURE' or (o.type == 'MESH' and len(o.data.polygons) > 0)]

# ---------------------------------------------------------------- hand pose baked into every body action
FING = [b.name for b in rig.data.bones if b.name[1:].startswith(("Thumb", "Index", "Middle", "Ring", "Pinky"))]
grip = bpy.data.actions.get("Hand_Grip")
def pose_from(act):
    vals = {}
    rig.animation_data.action = act
    bpy.context.scene.frame_set(1)
    for n in FING:
        vals[n] = rig.pose.bones[n].rotation_quaternion.copy()
    return vals
ad = rig.animation_data
for tr in list(ad.nla_tracks):
    tr.mute = True
GRIPQ = pose_from(grip) if grip else {}
for an in ("Idle", "Walk", "Run", "Attack1"):
    act = bpy.data.actions[an]
    ad.action = act
    f0, f1 = map(int, act.frame_range)
    for n, q in GRIPQ.items():
        pb = rig.pose.bones[n]
        pb.rotation_mode = 'QUATERNION'
        pb.rotation_quaternion = q
        pb.keyframe_insert("rotation_quaternion", frame=f0)
        pb.keyframe_insert("rotation_quaternion", frame=f1)
ad.action = bpy.data.actions["Idle"]
for tr in list(ad.nla_tracks):
    ad.nla_tracks.remove(tr)

# ---------------------------------------------------------------- textures: at most 1024 px
for img in bpy.data.images:
    if img.size[0] > 1024 or img.size[1] > 1024:
        s = 1024 / max(img.size)
        img.scale(max(1, int(img.size[0] * s)), max(1, int(img.size[1] * s)))

# ---------------------------------------------------------------- export
for o in bpy.context.selected_objects:
    o.select_set(False)
for o in export_objs:
    o.select_set(True)
vl.objects.active = rig
bpy.ops.export_scene.gltf(
    filepath=OUT, export_format='GLB', use_selection=True, use_visible=False,
    export_extras=True, export_yup=True, export_apply=False,
    export_image_format='JPEG', export_image_quality=85,
    export_animations=True, export_animation_mode='ACTIONS', export_force_sampling=True,
    export_anim_single_armature=True, export_def_bones=False, export_skins=True,
    export_optimize_animation_size=True)
tris = sum(sum(len(p.vertices) - 2 for p in o.data.polygons) for o in export_objs if o.type == 'MESH')
groups = {}
for o in export_objs:
    if o.type == 'MESH':
        groups.setdefault(o["group"], []).append(o.name)
print("size", os.path.getsize(OUT), "tris", tris)
print({k: len(v) for k, v in groups.items()})
print(groups)
