import { fit, compare, execute, judge } from "./engine.js";
import { readFileSync } from "node:fs";
const { mass, mu, offset, limit, force } = JSON.parse(readFileSync(0, "utf8"));
const c = {
  mass,
  mu,
  offset,
  limit,
  chassis: "rb",
  hand: "bh",
  camera: "wrist",
};
for (const [v, l, h] of [
  [mass, 100, 600],
  [mu, 18, 65],
  [offset, -25, 25],
  [limit, 8, 24],
  [force, 2, 24],
])
  if (!Number.isInteger(v) || v < l || v > h) throw Error("invalid parameter");
const demo = judge(execute(c, force), c);
if (!demo.pass) {
  console.log(JSON.stringify({ rejected: demo.why }));
  process.exit(0);
}
const labels = [{ mass, force }],
  w = fit(labels),
  rows = compare(c, w);
console.log(
  JSON.stringify({
    schema: "lab.2",
    c,
    labels,
    w,
    rows,
    real: [],
    frame: 180,
    tab: 3,
    target: force,
    active: "next",
    custom: rows[0].env,
    base_pass: rows.filter((x) => x.base.pass).length,
    next_pass: rows.filter((x) => x.next.pass).length,
  }),
);
