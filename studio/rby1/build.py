"""Rebuild the display mesh from Rainbow Robotics rby1-sdk. No private inputs.

Only the v1.0 kinematic tree, visual geometry declarations and referenced
visual OBJ files are used. Mesh edits: weld, simplify, crease, quantize, gzip.
"""
import argparse
from base64 import b64encode
from collections import defaultdict
import gzip
from hashlib import sha256
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import fast_simplification
import numpy as np

HERE = Path(__file__).resolve().parent
REV = "dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1"
DIGEST = "d730f674678d7395aaec4742a1f0668eed750646fab671f250c281ab25bf23a8"


def vector(node, key, default="0 0 0"):
    return [float(v) for v in node.get(key, default).split()]


def geometry(data):
    # OBJ triangles are already expressed in the local frame of the link.
    vertices, triangles = [], []
    for line in data.decode().splitlines():
        if line.startswith("v "):
            vertices.append([float(v) for v in line.split()[1:]])
        elif line.startswith("f "):
            triangles.append([int(v.split("/")[0]) - 1 for v in line.split()[1:]])
    points, remap = np.unique(vertices, axis=0, return_inverse=True)
    faces = remap.ravel()[np.array(triangles)]
    if len(faces) > 1400:
        target = min(4400, round(1100 + .16 * len(faces)))
        points, faces = fast_simplification.simplify(points, faces, target_count=target)
    a, b, c = points[faces].transpose(1, 0, 2)
    normals = np.cross(b-a, c-a)
    lengths = np.linalg.norm(normals, axis=1)
    keep = lengths > 1e-12
    normals = normals[keep] / lengths[keep, None]
    # Split sharp edges while retaining the curved housing surfaces.
    groups, sums, positions, indices = defaultdict(list), [], [], []
    for tri, normal in zip(faces[keep], normals):
        for i in tri:
            for j in groups[i]:
                if normal @ sums[j] > .84 * np.linalg.norm(sums[j]):
                    sums[j] += normal
                    break
            else:
                j = len(sums)
                groups[i].append(j)
                sums.append(normal.copy())
                positions.append(points[i])
            indices.append(j)
    xyz = np.rint(np.asarray(positions) * 80000)
    if np.max(np.abs(xyz)) > 32767 or len(xyz) > 65535:
        raise ValueError("Mesh outside quantization range")
    n = np.asarray(sums)
    n = np.rint(127 * n / np.linalg.norm(n, axis=1, keepdims=True))
    raw = xyz.astype("<i2").tobytes() + np.array(indices, "<u2").tobytes() + n.astype("i1").tobytes()
    return len(xyz), len(indices), raw + bytes(len(raw) % 2)


def build(folder):
    manifest = {}
    payload, meshes, links = bytearray(), {}, []

    def read(path):
        data = path.read_bytes()
        manifest[path.relative_to(folder).as_posix()] = sha256(data).hexdigest()
        return data

    def visit(node, parent):
        name = node.get("name")
        link = dict(name=name, parent=parent, pos=vector(node, "pos"),
                    quat=vector(node, "quat", "1 0 0 0"), meshes=[])
        if name.startswith(("ee_finger", "EE_BODY")):
            link["tool"] = "jaw"
        joint = node.find("joint")
        if joint is not None and name != "base":
            axis = np.array(vector(joint, "axis"))
            link["joint"] = dict(name=joint.get("name"), pivot=vector(joint, "pos"),
                                 axis=(axis / np.linalg.norm(axis)).tolist(), ref=0, home=0,
                                 limits=vector(joint, "range") if "range" in joint.attrib else None,
                                 slide=joint.get("type") == "slide")
        for inc in node.findall("include"):
            path = folder / inc.get("file")
            for geom in ET.fromstring(read(path)).findall("geom"):
                if geom.get("class") != "visual":
                    continue
                key = geom.get("mesh")
                if set(geom.attrib) != {"mesh", "material", "class"}:
                    raise ValueError(key)
                if key not in meshes:
                    n, count, raw = geometry(read(path.with_name(key + ".obj")))
                    meshes[key] = [len(payload), n, count, geom.get("material")]
                    payload.extend(raw)
                link["meshes"].append(key)
        links.append(link)
        for body in node.findall("body"):
            visit(body, name)

    model = ET.fromstring(read(folder / "rby1_v1.0.xml"))
    visit(model.find("./worldbody/body[@name='base']"), "world")
    digest = sha256(json.dumps(manifest, sort_keys=True).encode()).hexdigest()
    print(len(manifest), "inputs", digest, len(links), "links", len(meshes), "meshes")
    if digest != DIGEST:
        raise ValueError("Expected rby1-sdk " + REV)
    result = dict(source="Rainbow Robotics rby1-sdk " + REV, license="Apache-2.0, see LICENSE and NOTICE",
                  changes="Selected, welded, simplified and compressed visual links with split normals",
                  links=links, meshes=meshes, data=b64encode(gzip.compress(payload, mtime=0)).decode())
    (HERE / "robot.json").write_text(json.dumps(result, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk", type=Path, help="rby1-sdk checkout")
    build(parser.parse_args().sdk / "models/rby1a/mujoco")
