// With no arguments, exercise the self-contained public workcell.
import assert from "node:assert/strict";
import fs from "node:fs";
import { gunzipSync } from "node:zlib";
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
const { rig, station, cameras } = load(process.argv[2]);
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
assert.equal(count, local ? 43 : 41);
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
const wheel = 0.24 / (local ? 0.1 : 0.115);
const offset = local ? 0.228 : 0;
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
