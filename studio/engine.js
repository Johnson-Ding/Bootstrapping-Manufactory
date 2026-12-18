export const baseline = [8.5, 2],
  initial = { mass: 360, mu: 32, offset: 0, limit: 19 };
const clamp = (x, a, b) => Math.min(b, Math.max(a, x));
export function predict(w, c) {
  return clamp(w[0] + (w[1] * c.mass) / 360, 2, c.hand === "jaw" ? 14 : 24);
}
// One scalar action. Update a prior by regularized least squares over operator labels.
export function fit(labels) {
  let a = 0.08,
    b = 0,
    d = 0.08,
    e = a * baseline[0],
    f = d * baseline[1];
  for (const { mass, force } of labels) {
    const x = mass / 360;
    a++;
    b += x;
    d += x * x;
    e += force;
    f += force * x;
  }
  return [(e * d - b * f) / (a * d - b * b), (a * f - b * e) / (a * d - b * b)];
}
export function execute(c, force) {
  const frames = [];
  let stuck = true,
    z = 0,
    h = 0,
    v = 0;
  for (let i = 0; i <= 300; i++) {
    const t = i / 50,
      r = (x) => {
        x = clamp(x, 0, 1);
        return x * x * (3 - 2 * x);
      };
    const grip = r((t - 0.85) / 0.6) - r((t - 4.85) / 0.55);
    const x = -0.26 + 0.52 * r((t - 2.4) / 1.5),
      y =
        0.23 * (1 - r(t / 0.95)) +
        0.24 * (r((t - 1.5) / 0.9) - r((t - 3.9) / 0.9)) +
        0.23 * r((t - 5.3) / 0.7);
    const f = grip * Math.min(force, c.hand === "jaw" ? 14 : 24),
      margin =
        (f * c.mu) / 100 -
        (c.mass / 1000) *
          (9.81 + 1.6 * Math.sin(Math.PI * clamp((t - 2.4) / 1.5, 0, 1)));
    if (t < 1.5) z = x + c.offset / 1000;
    else if (t <= 4.8 && stuck) {
      if (
        Math.abs(c.offset) > (c.hand === "jaw" ? 10 : 16) ||
        margin < 0 ||
        f > c.limit
      )
        stuck = false;
      else {
        z = x + c.offset / 1000;
        h = y;
      }
    }
    if (!stuck) {
      v += 9.81 / 50;
      h = Math.max(0, h - v / 50);
    }
    frames.push({ t, x, y, z, h, f, margin, grip, stuck });
  }
  return frames;
}
// Score only the completed observations.
export function judge(frames, c) {
  const i = frames.findIndex((p) => p.f > c.limit || !p.stuck);
  const last = frames.at(-1);
  if (i >= 0)
    return {
      pass: false,
      i,
      why:
        frames[i].f > c.limit
          ? "over"
          : Math.abs(c.offset) > (c.hand === "jaw" ? 10 : 16)
            ? "miss"
            : "slip",
    };
  if (Math.abs(last.z - 0.26) > 0.012 || last.h > 0.001 || last.f > 0.01)
    return { pass: false, i: 240, why: "off" };
  return { pass: true, i: 270, why: "ok" };
}
export function compare(c, w) {
  return Array.from({ length: 48 }, (_, i) => trial(c, w, i));
}
export function trial(c, w, i) {
  const env = {
    ...c,
    mass: Math.round(c.mass * [0.72, 0.92, 1.06, 1.22][i % 4]),
    mu: c.mu + [-6, -2, 2, 6][(i >> 2) & 3],
    offset: c.offset + [-6, 0, 6][Math.floor(i / 16)],
  };
  return {
    env,
    ...Object.fromEntries(
      [
        ["base", baseline],
        ["next", w],
      ].map(([key, v]) => [key, judge(execute(env, predict(v, env)), env)]),
    ),
  };
}
