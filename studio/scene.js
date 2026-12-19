import rig from "./rig.json";
import * as T from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
export function scene(el) {
  const r = new T.WebGLRenderer({
      antialias: true,
      preserveDrawingBuffer: true,
    }),
    s = new T.Scene(),
    cam = new T.PerspectiveCamera(33, 1, 0.02, 40);
  r.setPixelRatio(Math.min(2, devicePixelRatio));
  el.append(r.domElement);
  s.background = new T.Color(0xe6eff8);
  r.shadowMap.enabled = true;
  r.shadowMap.type = T.PCFSoftShadowMap;
  const controls = new OrbitControls(cam, r.domElement);
  controls.minDistance = 0.65;
  controls.maxDistance = 6;
  controls.maxPolarAngle = 1.54;
  const V = (...a) => new T.Vector3(...a),
    white = 0xe8f1fa,
    dark = 0x172b43,
    blue = 0x1267ed,
    metal = 0x849bb4;
  function obj(geo, color, x, y, z, parent = s) {
    const m = new T.Mesh(
      geo,
      new T.MeshStandardMaterial({ color, roughness: 0.43, metalness: 0.13 }),
    );
    m.position.set(x, y, z);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  }
  const box = (w, h, d, c, x, y, z, p) =>
    obj(
      new RoundedBoxGeometry(w, h, d, 2, Math.min(0.024, w / 5, h / 5, d / 5)),
      c,
      x,
      y,
      z,
      p,
    );
  function cyl(a, b, c, x, y, z, p) {
    return obj(new T.CylinderGeometry(a, a, b, 36), c, x, y, z, p);
  }
  function rod(a, b, radius, c) {
    const u = cyl(radius, a.distanceTo(b), c, 0, 0, 0);
    u.position.lerpVectors(a, b, 0.5);
    u.quaternion.setFromUnitVectors(V(0, 1, 0), b.clone().sub(a).normalize());
    return u;
  }
  s.add(new T.HemisphereLight(0xffffff, 0xcbdafa, 2));
  const sun = new T.DirectionalLight(0xfffafa, 2.35);
  sun.position.set(3, 5, 2);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -2, right: 2, top: 2, bottom: -2 });
  sun.shadow.normalBias = 0.002;
  s.add(sun);
  box(20, 0.02, 20, 0xd3e1ee, 0, -0.012, 0).castShadow = false;
  s.add(new T.GridHelper(12, 60, 0x98bada, 0xb5cce1));
  const stock = s.children.length,
    legs = [],
    fingersAll = [],
    wrist = [];
  for (let k of [-1, 1]) {
    for (let j of [-1, 1]) {
      const x = k * 0.32,
        z = -0.45 + j * 0.22;
      cyl(0.122, 0.09, dark, x, 0.125, z).rotation.z = 1.57;
      cyl(0.081, 0.096, metal, x, 0.125, z).rotation.z = 1.57;
      cyl(0.05, 0.1, blue, x, 0.125, z).rotation.z = 1.57;
      const start = s.children.length;
      rod(V(x, 0.13, z), V(k * 0.24, 0.34, -0.45 + j * 0.32), 0.047, white);
      rod(
        V(k * 0.24, 0.34, -0.45 + j * 0.32),
        V(k * 0.18, 0.48, -0.45 + j * 0.12),
        0.052,
        dark,
      );
      legs.push(...s.children.slice(start));
      box(0.046, 0.72, 0.046, metal, k * 0.56, 0.36, 0.21 + j * 0.235);
    }
    box(1.24, 0.05, 0.035, dark, 0, 0.68, 0.21 + k * 0.25);
  }
  const base = new T.Group();
  s.add(base);
  box(0.68, 0.21, 0.59, white, 0, 0.21, -0.45, base);
  box(0.66, 0.09, 0.58, dark, 0, 0.34, -0.45, base);
  box(0.32, 0.04, 0.02, blue, 0, 0.235, -0.15, base);
  box(0.39, 0.19, 0.37, metal, 0, 0.405, -0.45, base);
  box(0.54, 0.18, 0.46, white, 0, 0.5, -0.45);
  box(0.46, 0.05, 0.4, dark, 0, 0.59, -0.45);
  rod(V(0, 0.56, -0.45), V(0, 0.88, -0.56), 0.102, dark);
  rod(V(0, 0.86, -0.56), V(0, 1.12, -0.43), 0.11, white);
  box(0.43, 0.31, 0.25, white, 0, 1.19, -0.43);
  box(0.27, 0.19, 0.02, dark, 0, 1.2, -0.3);
  for (let i = 0; i < 8; i++)
    box(0.014, 0.064, 0.012, metal, (i - 3.5) * 0.024, 1.2, -0.286);
  cyl(0.07, 0.15, dark, 0, 1.36, -0.43);
  box(0.26, 0.13, 0.16, white, 0, 1.475, -0.4);
  box(0.235, 0.09, 0.045, dark, 0, 1.475, -0.32);
  for (let k of [-1, 1]) {
    cyl(0.024, 0.03, blue, 0.073 * k, 1.475, -0.29).rotation.x = 1.57;
    cyl(0.015, 0.032, dark, 0.073 * k, 1.475, -0.287).rotation.x = 1.57;
  }
  box(1.28, 0.06, 0.61, white, 0, 0.73, 0.21);
  for (let k of [-1, 1]) {
    box(0.28, 0.009, 0.26, k > 0 ? 0xa6cdfa : 0xc5d3e2, k * 0.26, 0.764, 0.21);
    for (let j of [-1, 1])
      box(
        0.27,
        0.003,
        0.006,
        k > 0 ? blue : metal,
        k * 0.26,
        0.77,
        0.21 + j * 0.12,
      );
    for (let i = 0; i < 28; i++)
      box(
        0.002,
        i % 5 ? 0.008 : 0.019,
        0.002,
        metal,
        k * (i * 0.021 + 0.01),
        0.734,
        0.516,
      );
  }
  const part = cyl(0.049, 0.095, 0xff8735, 0, 0.82, 0.21);
  cyl(0.034, 0.003, dark, 0, 0.048, 0, part);
  cyl(0.022, 0.005, metal, 0, 0.049, 0, part);
  for (let j of [-1, 1]) cyl(0.05, 0.008, 0xab5019, 0, j * 0.033, 0, part);
  function arm(k) {
    const shoulder = V(k * 0.26, 1.27, -0.43);
    const ball = (p, a) => {
      const b = obj(new T.SphereGeometry(a, 32, 24), dark, ...p.toArray());
      cyl(a * 0.7, a * 1.65, white, 0, 0, 0, b).rotation.z = 1.57;
      cyl(a * 0.485, a * 1.72, blue, 0, 0, 0, b).rotation.z = 1.57;
      return b;
    };
    ball(shoulder, 0.099);
    const elbow = ball(shoulder, 0.079),
      joints = [0, 1].map(() => {
        const link = cyl(0.052, 0.485, dark, 0, 0, 0);
        cyl(0.063, 0.29, white, 0, 0, 0, link);
        cyl(0.064, 0.02, blue, 0, 0.105, 0, link);
        return link;
      });
    const hand = cyl(0.06, 0.06, dark, 0, 0, 0);
    cyl(0.052, 0.035, white, 0, -0.04, 0, hand);
    cyl(0.044, 0.014, blue, 0, -0.064, 0, hand);
    const camera = box(0.068, 0.042, 0.045, dark, 0, 0.012, 0.068, hand);
    wrist.push(camera);
    cyl(0.016, 0.019, blue, 0, 0, 0.024, camera).rotation.x = 1.57;
    const fingers = [0, 1, 2].map((i) => {
      const g = new T.Group();
      g.rotation.y = i * 2.094 + 0.35;
      hand.add(g);
      fingersAll.push([g, i]);
      const f = box(0.026, 0.075, 0.032, white, 0, -0.102, 0, g);
      box(0.023, 0.051, 0.029, dark, 0, -0.05, 0, f);
      box(0.01, 0.04, 0.028, blue, -0.011, -0.049, 0, f);
      return f;
    });
    return (p, g) => {
      hand.position.copy(p);
      fingers.forEach((f) => (f.position.x = 0.096 - g * 0.031));
      const axis = p.clone().sub(shoulder).normalize(),
        out = V(k, 0.72, -0.1);
      out.addScaledVector(axis, -out.dot(axis)).normalize();
      const mid = elbow.position
        .lerpVectors(p, shoulder, 0.5)
        .addScaledVector(
          out,
          Math.sqrt(
            Math.max(0, 0.485 ** 2 - p.distanceToSquared(shoulder) / 4),
          ),
        );
      joints.forEach((m, i) => {
        const a = i ? p : shoulder;
        m.position.lerpVectors(a, mid, 0.5);
        m.scale.y = a.distanceTo(mid) / 0.485;
        m.quaternion.setFromUnitVectors(
          V(0, 1, 0),
          mid.clone().sub(a).normalize(),
        );
      });
    };
  }
  const left = arm(-1),
    right = arm(1);
  right(V(0.53, 1.12, 0.025), 0.3);
  const line = new T.Line(
    new T.BufferGeometry(),
    new T.LineDashedMaterial({ color: blue, dashSize: 0.018, gapSize: 0.012 }),
  );
  s.add(line);
  const draw = () => r.render(s, cam);
  controls.addEventListener("change", draw);
  const demo = s.children.slice(stock),
    root = new T.Group();
  root.rotation.x = -Math.PI / 2;
  s.add(root);
  root.visible = false;
  const bodies = rig.hold[0][1].map(() => {
    const b = new T.Group();
    root.add(b);
    return b;
  });
  function pose(b, pos, [w, x, y, z]) {
    b.position.fromArray(pos);
    b.quaternion.set(x, y, z, w);
  }
  for (const [kind, id, [x, y, z], pos, q, color] of rig.parts) {
    const mesh = obj(
      kind === 6
        ? new T.BoxGeometry(2 * x, 2 * y, 2 * z)
        : new T.CylinderGeometry(x, x, 2 * y, 32).rotateX(Math.PI / 2),
      new T.Color(...color),
      0,
      0,
      0,
      bodies[id],
    );
    pose(mesh, pos, q);
  }
  let view = 0;
  function configure(c) {
    root.visible = false;
    demo.forEach((m) => (m.visible = true));
    base.visible = c.chassis === "rb";
    legs.forEach((m) => (m.visible = !base.visible));
    wrist.forEach((m) => (m.visible = c.camera === "wrist"));
    fingersAll.forEach(([m, i]) => {
      m.visible = i < 2 || c.hand !== "jaw";
      m.rotation.y =
        c.hand === "jaw" ? i * Math.PI : [0, Math.PI - 0.52, Math.PI + 0.52][i];
    });
    draw();
  }
  function replay(mode, idx) {
    root.visible = true;
    demo.forEach((m) => (m.visible = false));
    const [ms, ps, qs] = rig[mode][idx];
    bodies.forEach((b, i) => pose(b, ps[i], qs[i]));
    draw();
    return ms;
  }
  function focus(i) {
    view = i;
    controls.target.set(0, i ? 0.94 : 0.86, i ? 0.19 : 0);
    cam.position.set(
      ...(i === 2
        ? [0, 2.75, 0.2]
        : i
          ? [0.56, 1.36, 1.55]
          : [1.49, 1.77, 2.83]),
    );
    if (!i && cam.aspect < 1.32) cam.position.multiplyScalar(1.22);
    if (root.visible) {
      controls.target.set(i ? 0.52 : 0.22, i ? 0.91 : 0.8, i ? 0.315 : 0);
      cam.position.set(
        ...(i === 1
          ? [1.07, 1.1, 0.8]
          : i === 2
            ? [0.52, 2.15, 0.316]
            : [2.5, 1.65, 1.6]),
      );
    }
    controls.update();
    draw();
  }
  new ResizeObserver(() => {
    if (!el.clientWidth || !el.clientHeight) return;
    cam.aspect = el.clientWidth / el.clientHeight;
    cam.updateProjectionMatrix();
    r.setSize(el.clientWidth, el.clientHeight);
    focus(view);
  }).observe(el);
  return {
    focus,
    configure,
    replay,
    show(p) {
      left(V(p.x, 0.974 + p.y, 0.21), p.grip);
      part.position.set(p.z, 0.818 + p.h, 0.21);
      draw();
    },
    path(fs) {
      line.geometry.dispose();
      line.geometry = new T.BufferGeometry().setFromPoints(
        fs.filter((_, i) => i % 3 === 0).map((p) => V(p.x, 0.82 + p.y, 0.21)),
      );
      line.computeLineDistances();
    },
  };
}
