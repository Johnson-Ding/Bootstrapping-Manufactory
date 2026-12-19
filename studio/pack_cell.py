"""Blender background helper. Export evaluated split normals and batch per link/material."""
from collections import defaultdict
import gzip
import json
from pathlib import Path
import struct
import sys

import bpy
from mathutils import Matrix, Quaternion
import numpy as np


def local(pos, quat):
    return Matrix.Translation(pos) @ Quaternion(quat).to_matrix().to_4x4()


def mesh_arrays(mesh, matrix):
    mesh.calc_loop_triangles()
    verts = np.empty((len(mesh.vertices), 3), np.float32)
    normals = np.empty((len(mesh.loops), 3), np.float32)
    corners = np.empty(len(mesh.loops), np.int32)
    tris = np.empty((len(mesh.loop_triangles), 3), np.int32)
    mesh.vertices.foreach_get("co", verts.ravel())
    mesh.corner_normals.foreach_get("vector", normals.ravel())
    mesh.loops.foreach_get("vertex_index", corners)
    mesh.loop_triangles.foreach_get("loops", tris.ravel())
    mat = np.asarray(matrix)
    pos = verts @ mat[:3, :3].T + mat[:3, 3]
    normal = normals @ np.linalg.inv(mat[:3, :3])
    # Weld only identical vertex/normal pairs so machined edges stay sharp.
    data = np.column_stack((pos[corners], normal)).astype("<f4")
    _, idx, inv = np.unique(data.view("V24").ravel(), return_index=True, return_inverse=True)
    return data[idx], inv.ravel()[tris]


def pack(tmp):
    meta = json.loads((tmp / "input.json").read_text())
    transforms = meta.pop("parts")
    batches = defaultdict(list)
    materials = {}
    graph = bpy.context.evaluated_depsgraph_get()
    for ob in bpy.context.scene.objects:
        if ob.type != "MESH":
            continue
        matrix, body = ob.matrix_world, "station"
        prefix = ob.name.split(" ", 1)[0]
        key = str(int(prefix)) if prefix.isdigit() else ""
        if key in transforms:
            body, pos, quat = transforms[key]
            matrix = local(pos, quat)
        elif ob.name.startswith(("Window frame", "Upright", "Channel", "Wall rail", "Strip")):
            continue  # Open the camera side of the set for free orbit.
        elif ob.name.startswith(("0000 floor", "Floor joint", "Acoustic panel",
                                 "Partition ", "Panel.", "Divider", "Pale strip")):
            body = "room"
        mat = ob.active_material
        node = next(n for n in mat.node_tree.nodes if n.type == "BSDF_PRINCIPLED")
        materials[mat.name] = [list(mat.diffuse_color[:3]), node.inputs["Metallic"].default_value,
                               node.inputs["Roughness"].default_value,
                               node.inputs["Transmission Weight"].default_value,
                               node.inputs["Emission Strength"].default_value]
        ev = ob.evaluated_get(graph)
        mesh = ev.to_mesh()
        try:
            batches[body, mat.name].append(mesh_arrays(mesh, matrix))
        finally:
            ev.to_mesh_clear()
    with np.load(tmp / "jaw.npz") as arrays:
        for g, (body, pos, quat), rgb in meta.pop("jaws"):
            mesh = bpy.data.meshes.new("sdk_tool")
            mesh.from_pydata(arrays[f"v{g}"].tolist(), [], arrays[f"f{g}"].tolist())
            mesh.update()
            mesh.shade_smooth()
            mesh.set_sharp_from_angle(angle=0.56)
            key = "SDK " + str(rgb)
            materials[key] = [rgb, .26, .34, 0, 0]
            batches[body, key].append(mesh_arrays(mesh, local(pos, quat)))
            bpy.data.meshes.remove(mesh)
    missing = {link["name"] for link in meta["links"]} - {b for b, _ in batches}
    if missing:
        raise ValueError(f"Unmatched bodies: {missing}")
    parts, payload = [], bytearray()
    for (body, mat), meshes in batches.items():
        vertices = np.concatenate([v for v, _ in meshes])
        offsets = np.cumsum([0] + [len(v) for v, _ in meshes])
        indices = np.concatenate([f + n for (_, f), n in zip(meshes, offsets)]).astype("<u4")
        assert np.isfinite(vertices).all() and indices.max() < len(vertices)
        parts.append([body, mat, len(vertices), indices.size])
        payload.extend(vertices.tobytes())
        payload.extend(indices.tobytes())
    header = json.dumps(dict(**meta, materials=materials, parts=parts), allow_nan=False).encode()
    header += b" " * (-len(header) % 4)
    with gzip.open(tmp / "model.gz", "wb", compresslevel=3) as stream:
        stream.write(struct.pack("<4sI", b"RBC1", len(header)))
        stream.write(header)
        stream.write(payload)
    print(len(parts), "batches", len(materials), "materials", sum(p[3] for p in parts)//3, "triangles")


if __name__ == "__main__":
    pack(Path(sys.argv[-1]))
