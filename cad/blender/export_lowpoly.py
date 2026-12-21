"""Exports a low-poly, coloured version of nanotank.blend for the browser simulation viewer.

  blender --background nanotank.blend --python export_lowpoly.py -- OUT.json [MAX_TRIANGLES]
  blender --background --factory-startup --python export_lowpoly.py -- OUT.json [MAX_TRIANGLES] --glb nanotank.glb

Output: {"tris": [[x1,y1,z1, x2,y2,z2, x3,y3,z3, r,g,b], ...], "lens": [x,y,z]} in cm,
X forward, Y left, Z up, origin under the tank's centre. Each part is decimated to its share of
the triangle budget (big parts keep more), so the whole tank draws fast on a 2-D canvas.
"""
import json
import sys

import bmesh
import bpy

args = sys.argv[sys.argv.index("--") + 1:]
if "--glb" in args:                               # start from a .glb (e.g. the model edited by hand)
    glb = args[args.index("--glb") + 1]
    args = args[:args.index("--glb")]
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    bpy.ops.import_scene.gltf(filepath=glb)
OUT = args[0]
BUDGET = int(args[1]) if len(args) > 1 else 2200
SKIP = ("counter", "US quarter", "cam", "sun", "softbox")

deps = bpy.context.evaluated_depsgraph_get()
parts = []
for obj in bpy.context.scene.objects:
    if obj.type not in ("MESH", "CURVE") or obj.name.startswith(SKIP):
        continue
    ev = obj.evaluated_get(deps)
    me = ev.to_mesh()
    bm = bmesh.new()
    bm.from_mesh(me)
    bm.transform(obj.matrix_world)
    bmesh.ops.triangulate(bm, faces=bm.faces[:])
    mat = obj.material_slots[0].material if obj.material_slots else None
    rgb = list(mat.diffuse_color[:3]) if mat else [0.5, 0.5, 0.5]
    if mat and mat.use_nodes:                     # glTF imports keep the colour in the shader's Base Color
        bsdf = next((n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf is not None:
            rgb = list(bsdf.inputs["Base Color"].default_value[:3])
    area = sum(f.calc_area() for f in bm.faces)
    parts.append((obj.name, bm, rgb, area))
    ev.to_mesh_clear()

total_area = sum(p[3] for p in parts) or 1
tris = []
lens = None
for name, bm, rgb, area in parts:
    n = len(bm.faces)
    # small but structural parts keep their shape: the thin camera-stand fin vanished when it only
    # got its area's share, which left the camera module floating in the air
    floor = 400 if name.startswith("FPV Camera") else 60
    target = max(floor, int(BUDGET * (area / total_area) ** 0.8))
    if n > target:
        me = bpy.data.meshes.new("tmp")
        bm.to_mesh(me)
        o = bpy.data.objects.new("tmp", me)
        bpy.context.scene.collection.objects.link(o)
        mod = o.modifiers.new("dec", "DECIMATE")
        mod.ratio = target / n
        ev = o.evaluated_get(bpy.context.evaluated_depsgraph_get())
        me2 = ev.to_mesh()
        bm.free()
        bm = bmesh.new()
        bm.from_mesh(me2)
        bmesh.ops.triangulate(bm, faces=bm.faces[:])
        ev.to_mesh_clear()
        bpy.data.objects.remove(o)
    if name.startswith("lens glass"):
        vs = [v.co for v in bm.verts]
        lens = [sum(v[i] for v in vs) / len(vs) / 10.0 for i in range(3)]
    for f in bm.faces:
        v = [c / 10.0 for vert in f.verts for c in vert.co]   # mm -> cm
        tris.append([round(c, 2) for c in v] + [round(c, 3) for c in rgb])
    bm.free()

with open(OUT, "w") as fh:
    json.dump({"tris": tris, "lens": [round(c, 2) for c in lens] if lens else [0.9, 0, 1.6]}, fh, separators=(",", ":"))
print(f"exported {len(tris)} triangles to {OUT}; lens at {lens}")
