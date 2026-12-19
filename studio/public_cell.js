// RB-Y1A links from the Apache-2.0 SDK. See rby1/NOTICE and rby1/build.py.
// The workstation and articulated three-finger option are built independently.
import * as T from "three";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import robot from "./rby1/robot.json" with { type: "json" };
import { mechanism } from "./motion.js";
import { workshop } from "./workshop.js";

function surfaces() {
  const mat = (color, metalness = 0.15, roughness = 0.42) =>
    new T.MeshStandardMaterial({ color, metalness, roughness });
  const shell = mat(0xd7dbdf, 0.31, 0.39),
    dark = mat(0x272f38, 0.35, 0.4),
    black = mat(0x22282e, 0.23, 0.46),
    nickel = mat(0xafb8c1, 0.74, 0.27),
    alloy = mat(0x78838e, 0.65, 0.36),
    brass = mat(0xdb9028, 0.52, 0.33),
    jade = mat(0x58beb6),
    pad = mat(0x19212a, 0.05, 0.68);
  return { mat, shell, dark, black, nickel, alloy, brass, jade, pad };
}

// Draft small parts in mm, then bake each rigid subassembly by material.
function assembly() {
  const batches = new Map();
  function part(parent, geometry, material, x, y, z, rx, ry, rz) {
    geometry
      .rotateX(rx)
      .rotateY(ry)
      .rotateZ(rz)
      .translate(x, y, z)
      .scale(0.001, 0.001, 0.001);
    if (!batches.has(parent)) batches.set(parent, new Map());
    const groups = batches.get(parent);
    if (!groups.has(material)) groups.set(material, []);
    groups
      .get(material)
      .push(geometry.index ? geometry.toNonIndexed() : geometry);
  }
  function box(p, m, x, y, z, w, d, h, r = 0, rx = 0, ry = 0, rz = 0) {
    part(
      p,
      r ? new RoundedBoxGeometry(w, d, h, 1, r) : new T.BoxGeometry(w, d, h),
      m,
      x,
      y,
      z,
      rx,
      ry,
      rz,
    );
  }
  function pin(p, m, x, y, z, r, h, axis = "z", n = 24) {
    part(
      p,
      new T.CylinderGeometry(r, r, h, n),
      m,
      x,
      y,
      z,
      axis === "z" ? Math.PI / 2 : 0,
      0,
      axis === "x" ? Math.PI / 2 : 0,
    );
  }
  function join(station) {
    // Flatten the fixed assemblies only. Keep every animated link separate.
    station.updateMatrixWorld(true);
    station.traverse((child) => {
      if (child === station || !batches.has(child)) return;
      for (const [material, parts] of batches.get(child)) {
        const fixed = batches.get(station);
        if (!fixed.has(material)) fixed.set(material, []);
        for (const geo of parts)
          fixed.get(material).push(geo.applyMatrix4(child.matrixWorld));
      }
      batches.delete(child);
    });
    station.clear();
    for (const [parent, groups] of batches)
      for (const [mat, parts] of groups) {
        const combined = mergeGeometries(parts);
        combined.deleteAttribute("uv");
        const mesh = new T.Mesh(combined, mat);
        mesh.castShadow = !mat.transparent;
        mesh.receiveShadow = true;
        parent.add(mesh);
      }
  }
  return { part, box, pin, join };
}

async function robotMeshes(rig, paint) {
  const bytes = Uint8Array.from(atob(robot.data), (c) => c.charCodeAt(0));
  const stream = new Blob([bytes])
    .stream()
    .pipeThrough(new DecompressionStream("gzip"));
  const buf = await new Response(stream).arrayBuffer();
  const { mat, shell, dark, black, nickel, alloy } = paint;
  const silver = mat(0xd4d5db, 0.74, 0.27),
    red = mat(0xb02014);
  const cache = new Map();
  for (const { name, meshes } of robot.links) {
    for (const key of meshes) {
      if (!cache.has(key)) {
        const [offset, n, count, color] = robot.meshes[key];
        const geo = new T.BufferGeometry();
        const xyz = Float32Array.from(
          new Int16Array(buf, offset, n * 3),
          (v) => v / 80000,
        );
        geo.setAttribute("position", new T.BufferAttribute(xyz, 3));
        geo.setIndex(
          new T.BufferAttribute(new Uint16Array(buf, offset + n * 6, count), 1),
        );
        geo.setAttribute(
          "normal",
          new T.BufferAttribute(
            new Int8Array(buf, offset + n * 6 + count * 2, n * 3),
            3,
            true,
          ),
        );
        const level = parseInt(color);
        const surface =
          key === "base_3"
            ? dark
            : key.endsWith("_10") && key.startsWith("FT_")
              ? nickel
              : color === "178,0,0"
                ? red
                : level >= 230
                  ? key.startsWith("FT_")
                    ? silver
                    : shell
                  : level > 155
                    ? nickel
                    : level > 75
                      ? alloy
                      : level >= 60
                        ? dark
                        : black;
        const m = new T.Mesh(geo, surface);
        m.castShadow = m.receiveShadow = true;
        cache.set(key, m);
      }
      rig.bodies[name].add(cache.get(key).clone());
    }
  }
}

function kinematics() {
  const pose = { torso_1: 0.42, torso_2: -0.84, torso_3: 0.42, head_1: 0.92 };
  const links = structuredClone(robot.links);
  const cameras = {
    head: {
      body: "link_head_2",
      pos: [0.09, 0, 0.055],
      quat: [0.5, 0.5, -0.5, -0.5],
      fov: 77,
    },
  };
  for (const [side, s] of [
    ["left", 1],
    ["right", -1],
  ]) {
    [-0.35, 0.22 * s, -0.1 * s, -1.35, 0, 0.45, 0].forEach(
      (v, i) => (pose[side + "_arm_" + i] = v),
    );
    const palm = side + "_BH03",
      turn = side + "_rotor";
    links.push({
      parent: "link_" + side + "_arm_6",
      name: palm,
      pos: [0, 0, -0.202],
      quat: [0, 1, 0, 0],
    });
    cameras[side] = {
      body: palm,
      pos: [0, 0.005, 0.005],
      quat: [0, 1, 0, 0],
      fov: 105,
    };
    function hinge(parent, name, joint, pos, axis, limits) {
      links.push({
        parent,
        name,
        quat: [1, 0, 0, 0],
        pos,
        joint: {
          name: side + "_" + joint,
          ref: 0,
          axis,
          pivot: [0, 0, 0],
          limits,
        },
      });
    }
    hinge(palm, turn, "yaw", [0, -0.036, 0], [0, 0, 1], [-1.45, 1.45]);
    for (const [finger, x] of [
      ["f1", -0.028],
      ["f2", 0.028],
      ["thumb", 0],
    ]) {
      const thumb = finger === "thumb";
      hinge(
        thumb ? turn : palm,
        side + "_" + finger,
        finger + "_flex",
        [x, thumb ? 0 : 0.036, 0.043],
        [thumb ? -1 : 1, 0, 0],
        [-0.48, 0.66],
      );
    }
  }
  for (const { joint } of links) if (joint) joint.home = pose[joint.name] ?? 0;
  return { rig: mechanism(links), cameras };
}

// BH-03i layout from the project's research/hand/design.py. Fixed-bend
// digits each pivot at their own axle. The thumb base also rotates.
function hands(
  bodies,
  { box, pin },
  { mat, dark, black, nickel, brass, jade, pad },
) {
  const ivory = mat(0xece9da, 0.15, 0.32),
    gasket = mat(0xec7c19, 0.42, 0.3);
  for (const side of ["left", "right"]) {
    const palm = bodies[side + "_BH03"],
      rotor = bodies[side + "_rotor"];
    for (const [z, r, h, m] of [
      [-46, 31, 10, dark],
      [-39, 35, 4, gasket],
      [-35, 36, 6, nickel],
    ])
      pin(palm, m, 0, 0, z, r, h, "z", 40);
    box(palm, dark, 0, 0, -26, 110, 140, 12, 6);
    box(palm, gasket, 0, 0, -19, 110, 140, 2, 1);
    box(palm, ivory, 0, 0, -9, 114, 144, 18, 8);
    box(palm, pad, 0, 5, 1.5, 78, 14, 3, 1);
    pin(palm, nickel, 0, 5, 3, 6, 3);
    pin(palm, black, 0, 5, 4.5, 4.5, 1);
    for (const x of [-12, 12]) box(palm, jade, x, 5, 3.3, 2, 10, 0.6);
    pin(rotor, gasket, 0, 0, 0.5, 31, 1, "z", 48);
    pin(rotor, dark, 0, 0, 1, 29, 1, "z", 48);
    box(rotor, jade, 0, -27, 1.7, 3, 4, 1);
    for (const [name, x] of [
      ["f1", -28],
      ["f2", 28],
      ["thumb", 0],
    ]) {
      const joint = bodies[side + "_" + name],
        s = name === "thumb" ? -1 : 1;
      const base = s === 1 ? palm : rotor,
        y = s === 1 ? 36 : 0;
      box(base, brass, x, y, 3, 48, 40, 5, 2);
      box(base, dark, x, y, 21, 26, 34, 32, 3);
      for (const i of [-1, 1]) {
        pin(base, nickel, x + i * 19.5, y + i * 14, 6, 3, 4, "z", 12);
        pin(base, black, x + i * 19.5, y + i * 14, 8, 1.6, 0.8, "z", 6);
        box(base, jade, x, y + i * 17.8, 20, 22, 1.7, 18, 0.7);
        pin(joint, gasket, i * 14.8, 0, 0, 8, 1.6, "x");
        pin(joint, nickel, i * 16, 0, 0, 6, 1, "x");
        pin(joint, dark, i * 17, 0, 0, 2.5, 1, "x");
      }
      pin(joint, dark, 0, 0, 0, 10, 28, "x");
      box(joint, ivory, 0, 0, 23, 25, 18, 40, 3);
      const angle = (s * Math.PI) / 10;
      function tip(m, offset, length, w, d, h, r) {
        box(
          joint,
          m,
          0,
          -s * offset * Math.cos(angle) - length * Math.sin(angle),
          40 + length * Math.cos(angle) - s * offset * Math.sin(angle),
          w,
          d,
          h,
          r,
          angle,
        );
      }
      tip(ivory, 0, 17, 25, 18, 42, 4);
      tip(pad, 11, 21, 23, 4, 29, 1.9);
      for (let k = -3; k <= 3; k++)
        tip(dark, 13.4, 21 + k * 3.4, 16, 0.8, 1.6, 0);
    }
  }
}

export async function publicCell() {
  const { rig, cameras } = kinematics(),
    paint = surfaces(),
    parts = assembly();
  await robotMeshes(rig, paint);
  hands(rig.bodies, parts, paint);
  const station = new T.Group();
  rig.world.add(station);
  workshop(station, rig.world, parts, paint);
  parts.join(station);
  return { rig, station, cameras };
}
