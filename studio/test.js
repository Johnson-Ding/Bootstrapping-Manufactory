import assert from "node:assert/strict";
import {
  baseline,
  initial as c,
  predict,
  fit,
  execute,
  judge,
  compare,
} from "./engine.js";
const reason = (env, f) => judge(execute(env, f), env).why;
assert.equal(reason(c, predict(baseline, c)), "slip");
assert.equal(reason(c, 15), "ok");
assert.equal(reason(c, 20), "over");
assert.equal(reason({ ...c, offset: 17 }, 15), "miss");
assert.equal(reason({ ...c, offset: -14 }, 15), "off");
const w = fit([{ mass: 360, force: 15 }]),
  a = compare(c, w);
assert.deepEqual(a, compare(c, w));
assert.equal(new Set(a.map((r) => JSON.stringify(r.env))).size, 48);
assert.equal(a.filter((r) => r.base.pass).length, 12);
assert.equal(a.filter((r) => r.next.pass).length, 36);
assert.equal(a.filter((r) => r.base.pass && !r.next.pass).length, 0);
assert.equal(execute(c, 15).length, 301);
console.log("11 checks passed");
const jaw = { ...c, hand: "jaw", offset: 11 };
assert.equal(reason(jaw, 13), "miss");
assert.equal(reason({ ...c, offset: 11 }, 13), "ok");
assert.equal(predict([20, 2], jaw), 14);
assert.equal(execute(jaw, 21)[90].f, 14);
console.log("4 hardware checks passed");
