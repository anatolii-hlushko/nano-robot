"""Renders each STL part from three sides (Blender headless) so the assembly can be planned.

  blender --background --factory-startup --python inspect_parts.py -- OUT_DIR
"""
import math
import os
import sys

import bpy
from mathutils import Vector

FILES = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "files")
OUT = sys.argv[sys.argv.index("--") + 1]
os.makedirs(OUT, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "BLENDER_WORKBENCH"
scene.display.shading.light = "STUDIO"
scene.display.shading.color_type = "SINGLE"
scene.render.resolution_x = scene.render.resolution_y = 360
cam_data = bpy.data.cameras.new("cam")
cam_data.type = "ORTHO"
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam

for fname in sorted(os.listdir(FILES)):
    if not fname.endswith(".stl"):
        continue
    for o in list(scene.objects):
        if o.type == "MESH":
            bpy.data.objects.remove(o)
    bpy.ops.wm.stl_import(filepath=os.path.join(FILES, fname))
    obj = bpy.context.selected_objects[0]
    bb = [obj.matrix_world @ Vector(c) for c in obj.bound_box]
    center = sum(bb, Vector()) / 8
    size = max((max(v[i] for v in bb) - min(v[i] for v in bb)) for i in range(3))
    cam_data.ortho_scale = size * 1.3
    for name, d in (("top", Vector((0, 0, 1))), ("front", Vector((0, -1, 0))), ("side", Vector((1, 0, 0)))):
        cam.location = center + d * size * 3
        cam.rotation_euler = (center - cam.location).to_track_quat("-Z", "Y" if name == "top" else "Z").to_euler()
        scene.render.filepath = os.path.join(OUT, f"{os.path.splitext(fname)[0]}_{name}.png")
        bpy.ops.render.render(write_still=True)
print("done")
