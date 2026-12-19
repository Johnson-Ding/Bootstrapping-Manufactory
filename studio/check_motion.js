// With no arguments, exercise the self-contained public workcell.
import assert from "node:assert/strict";
import fs from "node:fs";
import { gunzipSync } from "node:zlib";
import { Box3 } from "three";
import { readPack } from "./workcell.js";
import { publicCell } from "./public_cell.js";
import { sample } from "./motion.js";

function load(path) {
  if (!path) return publicCell();
  const bytes = gunzipSync(fs.readFileSync(path));
  return readPack(
    bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength),
  );
}
const local = !!process.argv[2];
const { rig, station, cameras } = await load(process.argv[2]);
for (const name of ["left", "right", "head"])
  assert(rig.bodies[cameras[name].body]);
const { home, joints, bodies } = rig;
const q = { ...home };
function matrices(p, tool = "bh") {
  rig.apply(p, tool);
  return Object.fromEntries(
    Object.entries(bodies)
      .filter(([id]) => id !== "world")
      .map(([id, b]) => [id, b.matrixWorld.toArray()]),
  );
}
const start = matrices(q);
const count = Object.keys(start).length;
assert.equal(count, local ? 43 : 44);
if (!local) {
  const windows = station.children
    .filter((m) => m.material.transparent)
    .map((m) => new Box3().setFromObject(m))
    .sort((a, b) => a.min.z - b.min.z);
  assert.equal(windows.length, 2);
  const [door, lid] = windows;
  assert(
    door.min.x < 0.37 &&
      door.max.x > 0.7 &&
      door.min.z > 0.8 &&
      door.max.z > 1.15,
  );
  assert(lid.min.z > 1.35 && lid.max.z > 1.47 && lid.min.x > 0.7);
  let draws = 0,
    triangles = 0;
  rig.world.traverseVisible((m) => {
    if (!m.isMesh) return;
    const geo = m.geometry;
    geo.computeBoundingSphere();
    assert(
      Number.isFinite(geo.boundingSphere.radius) &&
        geo.boundingSphere.radius > 0,
    );
    if (geo.index)
      for (const i of geo.index.array)
        assert(i < geo.attributes.position.count);
    triangles += (geo.index?.count ?? geo.attributes.position.count) / 3;
    draws++;
  });
  assert(draws < 190 && triangles > 100000 && triangles < 160000);
  console.log(
    draws,
    "visible meshes,",
    triangles,
    "triangles, hinged glass and lid present",
  );
}
const fixed = station.children.map((m) => m.matrixWorld.toArray());
for (const [id, b] of Object.entries(bodies)) {
  if (id === "world") continue;
  assert(
    b.children.some(
      (c) => c.isMesh && c.geometry.attributes.position.count > 0,
    ),
    id,
  );
}
for (const [name, j] of Object.entries(joints)) {
  const at = {
    ...home,
    [name]: j.limits ? j.limits[0] + 0.3 * (j.limits[1] - j.limits[0]) : 0.6,
  };
  const changed = matrices(at);
  assert(
    Object.keys(start).some(
      (id) => JSON.stringify(changed[id]) !== JSON.stringify(start[id]),
    ),
    name,
  );
}
rig.move(q, 0.24, 0);
const wheel = 0.24 / 0.1;
const offset = 0.228;
assert(
  Math.abs(q.left_wheel + wheel) < 1e-6 &&
    Math.abs(q.right_wheel + wheel) < 1e-6,
);
rig.move(q, 0, Math.PI / 2);
rig.move(q, 0.35, 0);
assert(
  Math.abs(q.x - home.x - 0.24 - offset) < 1e-6 &&
    Math.abs(q.y - home.y - 0.35 + offset) < 1e-6,
);
const moved = matrices(q);
for (const id of Object.keys(start))
  assert.notDeepEqual(start[id], moved[id], id);
assert.deepEqual(
  station.children.map((m) => m.matrixWorld.toArray()),
  fixed,
);
matrices(home);
for (const side of ["left", "right"]) {
  const hand = bodies[side + "_BH03"];
  const finger = bodies[side + "_thumb"];
  const previous = finger.matrixWorld.clone();
  matrices({ ...home, [side + "_yaw"]: 0.55 });
  assert(!finger.matrixWorld.equals(previous) && hand.visible);
  matrices(home);
}
matrices(home, "jaw");
assert(!bodies.left_BH03.visible && bodies.EE_BODY_L.visible);
for (let i = 0; i <= 600; i++) {
  const p = sample(rig, i / 50);
  for (const [name, j] of Object.entries(joints)) {
    assert(Number.isFinite(p[name]));
    if (j.limits)
      assert(p[name] >= j.limits[0] && p[name] <= j.limits[1], name);
  }
}
assert.deepEqual(matrices(sample(rig, 12)), start);
const samples = [0, 2, 3.6, 5.4, 7, 10, 12].map((t) => {
  const p = sample(rig, t);
  return { t, q: p, bodies: matrices(p) };
});
if (process.argv[3]) fs.writeFileSync(process.argv[3], JSON.stringify(samples));
console.log(
  count +
    " mesh bodies moved, station fixed, 601 samples in range, reset exact",
);
