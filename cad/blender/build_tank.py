"""Builds a 3D model of the Camera NanoTank in Blender from the CAD parts plus the photos.

  blender --background --factory-startup --python build_tank.py -- OUT_DIR

Printed parts come from ../files (body, sides, wheels, camera stand) at their real size in mm.
Parts the CAD doesn't include are modelled from the four photos in docs/images, scaled with the
US quarter in them (24.26 mm): rubber-band tracks, the XIAO ESP32S3 Sense board with its camera,
the T-shaped antenna, the charging lead and the side screws.

Axes: X = forward (camera end), Y = left, Z = up; 1 Blender unit = 1 mm (scene unit scale 0.001).
Writes nanotank.blend, nanotank.glb and preview renders matching the photo angles.
"""
import math
import os
import sys

import bmesh
import bpy
from mathutils import Matrix, Vector

HERE = os.path.dirname(os.path.abspath(__file__))
FILES = os.path.join(os.path.dirname(HERE), "files")
OUT = sys.argv[sys.argv.index("--") + 1] if "--" in sys.argv else HERE
os.makedirs(OUT, exist_ok=True)

bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system = "METRIC"
scene.unit_settings.scale_length = 0.001
scene.unit_settings.length_unit = "MILLIMETERS"


# ---------------------------------------------------------------- materials
def mat(name, rgb, rough=0.5, metal=0.0, emit=None):
    m = bpy.data.materials.new(name)
    m.use_nodes = True
    p = m.node_tree.nodes.get("Principled BSDF")
    p.inputs["Base Color"].default_value = (*rgb, 1)
    p.inputs["Roughness"].default_value = rough
    p.inputs["Metallic"].default_value = metal
    if emit:
        p.inputs["Emission Color"].default_value = (*emit, 1)
        p.inputs["Emission Strength"].default_value = 2.0
    m.diffuse_color = (*rgb, 1)
    return m


PLA = mat("grey PLA", (0.11, 0.11, 0.115), 0.55)        # mid/dark grey as in the photos
PLA_LIGHT = mat("grey PLA wheels", (0.14, 0.14, 0.145), 0.55)
RUBBER = mat("rubber band", (0.62, 0.62, 0.64), 0.85)   # the photos show pale grey bands
PCB = mat("PCB", (0.03, 0.04, 0.035), 0.4)
GOLD = mat("gold pads", (0.85, 0.65, 0.25), 0.3, 1.0)
STEEL = mat("steel", (0.75, 0.75, 0.78), 0.25, 1.0)
BLACK = mat("black plastic", (0.015, 0.015, 0.015), 0.5)
FPC = mat("flex cable", (0.85, 0.45, 0.08), 0.4)
WHITE = mat("white connector", (0.92, 0.92, 0.9), 0.5)
RED = mat("red wire", (0.7, 0.03, 0.03), 0.5)
GLASS = mat("lens", (0.02, 0.03, 0.05), 0.05, 0.0)


def assign(obj, m):
    obj.data.materials.clear()
    obj.data.materials.append(m)
    return obj


# ---------------------------------------------------------------- helpers
def import_stl(name, matrix, m):
    bpy.ops.wm.stl_import(filepath=os.path.join(FILES, name))
    o = bpy.context.selected_objects[0]
    o.data.transform(matrix)
    o.name = os.path.splitext(name)[0]
    bpy.ops.object.shade_smooth_by_angle()
    return assign(o, m)


def bounds(o):
    vs = [o.matrix_world @ v.co for v in o.data.vertices]
    return Vector([min(v[i] for v in vs) for i in range(3)]), Vector([max(v[i] for v in vs) for i in range(3)])


def move(o, d):
    o.data.transform(Matrix.Translation(d))


def box(name, size, loc, m, rot=(0, 0, 0), bevel=0.0):
    bpy.ops.mesh.primitive_cube_add(size=1, location=loc, rotation=rot)
    o = bpy.context.active_object
    o.name = name
    o.scale = size
    bpy.ops.object.transform_apply(scale=True)
    if bevel:
        mod = o.modifiers.new("bevel", "BEVEL")
        mod.width = bevel
        mod.segments = 3
    return assign(o, m)


def cyl(name, r, depth, loc, m, rot=(0, 0, 0), verts=32):
    bpy.ops.mesh.primitive_cylinder_add(radius=r, depth=depth, location=loc, rotation=rot, vertices=verts)
    o = bpy.context.active_object
    o.name = name
    bpy.ops.object.shade_smooth()
    return assign(o, m)


def tube(name, points, r, m):
    """A wire/cable through 3D points."""
    cu = bpy.data.curves.new(name, "CURVE")
    cu.dimensions = "3D"
    cu.bevel_depth = r
    cu.bevel_resolution = 4
    sp = cu.splines.new("NURBS")
    sp.points.add(len(points) - 1)
    for p, c in zip(sp.points, points):
        p.co = (*c, 1)
    sp.use_endpoint_u = True
    sp.order_u = 3
    o = bpy.data.objects.new(name, cu)
    scene.collection.objects.link(o)
    o.data.materials.append(m)
    return o


# ---------------------------------------------------------------- printed parts (CAD)
# Body and sides are printed lying flat: their XY outline is the tank's side silhouette and
# their Z is across the tank. Rotate so the outline stands in the XZ plane.
stand_up = Matrix.Rotation(math.radians(90), 4, "X")      # Y -> Z, Z -> -Y
body = import_stl("nanotank_v2_body.stl", stand_up, PLA)
lo, hi = bounds(body)
move(body, Vector((-(lo.x + hi.x) / 2, -(lo.y + hi.y) / 2, 0)))
lo, hi = bounds(body)
BODY_W = hi.y - lo.y                         # ~18.2 mm across

sides = []
for side, fname in ((+1, "nanotank_v2_side_tau.stl"), (-1, "nanotank_v2_right_side_tau.stl")):
    # both plates stand up the same way (top stays up); the right one is then turned round to face out
    # (rotating it the other way about X had flipped it upside down)
    m = stand_up if side > 0 else Matrix.Rotation(math.radians(180), 4, "Z") @ stand_up
    o = import_stl(fname, m, PLA)
    slo, shi = bounds(o)
    # flat face against the body side, boss pointing outward
    gap = 1.2                                  # room for the rubber-band track between body and plate
    y_in = BODY_W / 2 + gap
    move(o, Vector((-(slo.x + shi.x) / 2, (y_in - slo.y) if side > 0 else (-y_in - shi.y), 0)))
    sides.append(o)

# vertical placement: track bottom on the ground. The plate's bottom edge + band thickness = z 0.
plo, phi = bounds(sides[0])
BAND = 0.9
lift = -plo.z + BAND
for o in [body] + sides:
    move(o, Vector((0, 0, lift)))
plo, phi = bounds(sides[0])
blo, bhi = bounds(body)
# align body height to the plates' top (the plates' rounded corners are the axle bosses)
move(body, Vector((0, 0, phi.z - bhi.z - 0.5)))
blo, bhi = bounds(body)

PLATE_H = phi.z - plo.z
AXLE_Z = phi.z - 5.0                          # boss centres ~5 mm below the plate top
AXLE_X = (phi.x - plo.x) / 2 - 5.0            # ~13 mm from the centre

# wheels: motor wheel (10 mm) at the rear axle of one side and front of the other (staggered motors),
# small lower wheels (5.2 mm) at the other ends; all inside the track, between plate and body.
for side in (+1, -1):
    y = side * (BODY_W / 2 + 0.6)
    for x, fname in ((-AXLE_X if side > 0 else AXLE_X, "nanotank_v1_motor_wheel.stl"),
                     (AXLE_X if side > 0 else -AXLE_X, "nanotank_v1_lower_wheel.stl")):
        w = import_stl(fname, Matrix.Rotation(math.radians(90), 4, "X"), PLA_LIGHT)
        wlo, whi = bounds(w)
        move(w, Vector((x - (wlo.x + whi.x) / 2, y - (wlo.y + whi.y) / 2, AXLE_Z - (wlo.z + whi.z) / 2)))

# ---------------------------------------------------------------- rubber-band tracks
# A band stretched around the plate's outline: the convex hull of the plate silhouette, offset out.
for side, plate in zip((+1, -1), sides):
    pts = {(round(v.co.x, 1), round(v.co.z, 1)) for v in plate.data.vertices}
    pts = sorted(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    cx = sum(p[0] for p in hull) / len(hull)
    cz = sum(p[1] for p in hull) / len(hull)
    bm = bmesh.new()
    y0 = side * (BODY_W / 2 + 0.1)
    y1 = side * (BODY_W / 2 + 0.1 + 4.0)
    ring_in, ring_out = [], []
    for (x, z) in hull:
        dx, dz = x - cx, z - cz
        n = math.hypot(dx, dz) or 1
        xi, zi = x + dx / n * 0.15, z + dz / n * 0.15
        xo, zo = x + dx / n * BAND, z + dz / n * BAND
        ring_in.append((bm.verts.new((xi, y0, zi)), bm.verts.new((xi, y1, zi))))
        ring_out.append((bm.verts.new((xo, y0, zo)), bm.verts.new((xo, y1, zo))))
    k = len(hull)
    for i in range(k):
        j = (i + 1) % k
        a0, a1 = ring_in[i]
        b0, b1 = ring_in[j]
        c0, c1 = ring_out[i]
        d0, d1 = ring_out[j]
        bm.faces.new((c0, d0, d1, c1))      # outer running surface
        bm.faces.new((a0, a1, b1, b0))      # inner surface
        bm.faces.new((a0, b0, d0, c0))      # edges
        bm.faces.new((a1, c1, d1, b1))
    me = bpy.data.meshes.new(f"track_{'L' if side > 0 else 'R'}")
    bm.to_mesh(me)
    bm.free()
    o = bpy.data.objects.new(me.name, me)
    scene.collection.objects.link(o)
    o.data.materials.append(RUBBER)

# side screws (M2 flat heads) through the plates
for side, plate in zip((+1, -1), sides):
    slo, shi = bounds(plate)
    y = shi.y if side > 0 else slo.y
    for x in (-10.5, 10.5):
        cyl("screw", 1.9, 0.6, (x, y + side * 0.2, plo.z + 3.4), STEEL, rot=(math.radians(90), 0, 0), verts=20)

# ---------------------------------------------------------------- XIAO ESP32S3 Sense on top
TOP = bhi.z - 2.0                                  # the board stack nests between the plates' tops
X_LEN, X_WID = 21.0, 17.8
pcb = box("XIAO ESP32S3", (X_LEN, X_WID, 1.2), (-1.5, 0, TOP + 0.6), PCB, bevel=0.3)
box("Sense expansion board", (X_LEN, X_WID, 1.0), (-1.5, 0, TOP + 2.4), PCB, bevel=0.3)
box("USB-C", (7.4, 9.0, 3.2), (-1.5 - X_LEN / 2 + 3.0, 0, TOP + 4.5), STEEL, bevel=0.6)
box("FPC connector", (3.8, 14.0, 2.0), (-1.5 + X_LEN / 2 - 3.0, 0, TOP + 3.9), WHITE, bevel=0.2)
box("RF shield", (8.0, 8.0, 1.0), (-4.5, 3.5, TOP + 1.7), STEEL)
for i in range(7):                                   # castellated pads along both long edges
    for s in (+1, -1):
        box("pad", (1.2, 0.6, 1.3), (-1.5 - X_LEN / 2 + 2 + i * 2.54, s * X_WID / 2, TOP + 0.6), GOLD)

# camera: OV2640 module on its flex, held up by the printed prop-up stand at the front
# the stand's support fin runs front-to-back behind the camera (perpendicular to the camera face),
# its tall end at the front holding the camera module
stand = import_stl("FPV Camera prop-up stand.stl", Matrix.Identity(4), PLA)
slo, shi = bounds(stand)
# the stand sits mid-board, the camera module rests on its front face, above the FPC connector
move(stand, Vector((2.0 - (slo.x + shi.x) / 2, -(slo.y + shi.y) / 2, TOP + 3.4 - slo.z)))
slo, shi = bounds(stand)
cam_z = shi.z - 4.4
# mount the module ON the fin: its back face sits on the fin's front edge at the module's own height
# (the stand's overall front x is at its base, so using it left the module hanging in the air)
fin = [stand.matrix_world @ v.co for v in stand.data.vertices]
fin_front = max(v.x for v in fin if cam_z - 4.25 <= v.z <= cam_z + 4.25)
cam_x = fin_front + 1.3 - 0.2                     # 0.2 mm overlap = glued on
box("camera module", (2.6, 8.5, 8.5), (cam_x, 0, cam_z), BLACK, bevel=0.4)
cyl("lens barrel", 3.0, 2.6, (cam_x + 2.4, 0, cam_z), BLACK, rot=(0, math.radians(90), 0))
cyl("lens glass", 1.6, 0.4, (cam_x + 3.75, 0, cam_z), GLASS, rot=(0, math.radians(90), 0))
tube("camera flex", [(cam_x - 1.2, 0, cam_z - 4.2), (cam_x - 2.5, 0, TOP + 4.5), (-1.5 + X_LEN / 2 - 3.0, 0, TOP + 4.8)], 0.35, FPC)

# ---------------------------------------------------------------- T antenna (U.FL, stands behind the camera)
ant_base = (-1.5 + X_LEN / 2 - 2.5, X_WID / 2 - 1.5, TOP + 3.0)   # front-left corner, beside the camera
mast_top = (ant_base[0] - 3.0, ant_base[1] + 1.5, ant_base[2] + 34.0)
tube("antenna cable", [ant_base, (ant_base[0] + 1.0, ant_base[1] - 1.0, ant_base[2] + 12), mast_top], 0.55, BLACK)
cyl("antenna hub", 1.3, 7.0, (mast_top[0], mast_top[1], mast_top[2] + 1.0), BLACK)
bar = cyl("antenna elements", 0.7, 52.0, (mast_top[0], mast_top[1], mast_top[2] + 2.5), BLACK,
          rot=(0, math.radians(90), math.radians(35)))

# ---------------------------------------------------------------- battery lead with the 51005 plug (rear)
rear = blo.x
lead = [(rear + 3, -5.0, TOP - 2.0), (rear - 4, -9.0, TOP - 3.0), (rear - 12, -12.0, TOP - 5.0), (rear - 18, -15.0, TOP - 7.0)]
tube("lead red", [(x, y + 0.6, z) for x, y, z in lead], 0.45, RED)
tube("lead black", [(x, y - 0.6, z) for x, y, z in lead], 0.45, BLACK)
box("51005 plug", (7.0, 4.0, 3.5), (rear - 21.5, -16.0, TOP - 7.5), WHITE, rot=(0, 0, math.radians(-20)), bevel=0.3)
box("power switch", (5.5, 3.0, 3.0), (rear - 0.5, -9.5, TOP - 3.5), WHITE, bevel=0.3)
tube("switch wires", [(rear + 2, -3.0, TOP + 1.0), (rear + 0.5, -6.0, TOP + 2.5), (rear - 0.5, -9.0, TOP - 1.0)], 0.35, RED)
# red battery wires looping over the board's right side (as in the side photos)
tube("battery wire loop", [(rear + 4, -7.5, TOP + 1.5), (rear + 8, -9.5, TOP + 5.5), (rear + 13, -8.0, TOP + 6.0),
                           (rear + 17, -9.0, TOP + 3.5), (rear + 20, -8.5, TOP + 1.0)], 0.35, RED)

# ---------------------------------------------------------------- scene: floor, lights, cameras, renders
bpy.ops.mesh.primitive_plane_add(size=400, location=(0, 0, 0))
floor = bpy.context.active_object
floor.name = "counter"
assign(floor, mat("stone counter", (0.78, 0.76, 0.72), 0.35))
cyl("US quarter (24.26 mm, for scale)", 12.13, 1.75, (-20, 32, 0.88), STEEL, verts=64)

world = bpy.data.worlds.new("world")
world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.9, 0.9, 0.92, 1)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.6
scene.world = world
sun = bpy.data.objects.new("sun", bpy.data.lights.new("sun", "SUN"))
sun.data.energy = 3.0
sun.rotation_euler = (math.radians(40), math.radians(15), math.radians(30))
scene.collection.objects.link(sun)
area = bpy.data.objects.new("softbox", bpy.data.lights.new("softbox", "AREA"))
area.data.energy = 4000
area.data.size = 300
area.location = (60, -80, 160)
area.rotation_euler = (math.radians(30), 0, math.radians(35))
scene.collection.objects.link(area)

try:
    scene.render.engine = "BLENDER_EEVEE_NEXT"
except TypeError:
    scene.render.engine = "BLENDER_EEVEE"
scene.render.resolution_x, scene.render.resolution_y = 900, 1200
cam_data = bpy.data.cameras.new("cam")
cam_data.lens = 50
cam_data.clip_start = 1
cam = bpy.data.objects.new("cam", cam_data)
scene.collection.objects.link(cam)
scene.camera = cam
target = Vector((0, 0, 14))
views = {  # matching the four photos: (azimuth deg from the front, elevation deg, distance mm)
    "front_camera": (15, 32, 210),
    "side_antenna": (100, 30, 230),
    "rear": (215, 30, 230),
    "side_wiring": (-70, 34, 230),
}
for name, (az, el, dist) in views.items():
    a, e = math.radians(az), math.radians(el)
    cam.location = target + Vector((math.cos(a) * math.cos(e), math.sin(a) * math.cos(e), math.sin(e))) * dist
    cam.rotation_euler = (target - cam.location).to_track_quat("-Z", "Y").to_euler()
    scene.render.filepath = os.path.join(OUT, f"render_{name}.png")
    bpy.ops.render.render(write_still=True)

bpy.ops.wm.save_as_mainfile(filepath=os.path.join(OUT, "nanotank.blend"))
bpy.ops.export_scene.gltf(filepath=os.path.join(OUT, "nanotank.glb"), export_format="GLB", use_selection=False)
print("built:", OUT)
