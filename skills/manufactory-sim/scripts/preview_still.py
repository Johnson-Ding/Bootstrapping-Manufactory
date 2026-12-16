"""Single-frame station preview for Blender 5.x. No timeline or video export."""
import json
from pathlib import Path
import sys
import bpy
import numpy as np
from mathutils import Matrix, Vector

root = Path(sys.argv[-1])
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples = 12
scene.cycles.use_denoising = True
scene.render.resolution_x, scene.render.resolution_y = 1120, 700
scene.render.resolution_percentage = 100
scene.world = bpy.data.worlds.new("Ambient")
scene.world.color = (.35, .4, .48)

def paint(obj, rgb):
    mat = bpy.data.materials.new("Surface")
    mat.diffuse_color = (*rgb, 1.)
    mat.use_nodes = True
    shader = mat.node_tree.nodes.get("Principled BSDF")
    shader.inputs["Base Color"].default_value = (*rgb, 1.)
    shader.inputs["Roughness"].default_value = .45
    obj.data.materials.append(mat)

bpy.ops.mesh.primitive_plane_add(size=80, location=(0,0,-.001))
paint(bpy.context.object, (.16,.2,.24))
for index, (kind, centre, rotation, half, color, body) in enumerate(json.loads((root/"objects.json").read_text())):
    if kind == 7:
        mesh = bpy.data.meshes.new(body)
        with np.load(root/f"{index}.npz", allow_pickle=False) as arrays:
            mesh.from_pydata(arrays["v"].tolist(), [], arrays["f"].tolist())
        mesh.update()
        obj = bpy.data.objects.new(body, mesh)
        scene.collection.objects.link(obj)
    elif kind == 6:
        bpy.ops.mesh.primitive_cube_add(size=2)
        obj = bpy.context.object
        obj.scale = half
        bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
        edges = obj.modifiers.new("Edges", "BEVEL")
        edges.width = min(.004, min(half)/3)
        edges.segments = 3
    elif kind == 5:
        bpy.ops.mesh.primitive_cylinder_add(radius=half[0], depth=half[1]*2)
        obj = bpy.context.object
    else:
        continue
    obj.location = centre
    obj.rotation_euler = Matrix(np.reshape(rotation,(3,3)).tolist()).to_euler()
    paint(obj,color)

for pos, power in [((2,-2,4),320),((-1,3,3),270)]:
    bpy.ops.object.light_add(type="AREA", location=pos)
    light = bpy.context.object
    light.data.energy = power
    light.data.size = 3
    light.rotation_euler = (Vector((.5,0,.75))-light.location).to_track_quat("-Z","Y").to_euler()

camera = json.loads((root/"camera.json").read_text())
bpy.ops.object.camera_add(location=camera["pos"])
scene.camera = bpy.context.object
scene.camera.rotation_euler = Matrix(np.reshape(camera["rot"], (3,3)).tolist()).to_euler()
lens = scene.camera.data
lens.sensor_fit = "VERTICAL"
lens.lens = lens.sensor_height / (2*np.tan(np.deg2rad(camera["fovy"])/2))
scene.render.image_settings.file_format = "PNG"
scene.render.filepath = str(root/"studio.png")
bpy.ops.render.render(write_still=True)
