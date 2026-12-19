// Original illustrative geometry, joint ranges and optics. No imported asset data.
// Local frame: X forward, Y left, Z up. Lengths in metres, angles in radians.
import * as T from "three";
import { RoundedBoxGeometry } from "three/addons/geometries/RoundedBoxGeometry.js";
import { mechanism } from "./motion.js";

export function publicCell() {
  const X = [1, 0, 0],
    Y = [0, 1, 0],
    Z = [0, 0, 1],
    zero = [0, 0, 0];
  const links = [];
  function link(
    parent,
    name,
    pos,
    axis,
    home = 0,
    limits = [-1.5, 1.5],
    jointName = name,
    slide = false,
    tool,
  ) {
    links.push({
      parent,
      name,
      pos,
      quat: [1, 0, 0, 0],
      tool,
      joint: axis && {
        name: jointName,
        axis,
        home,
        limits,
        pivot: zero,
        ref: 0,
        slide,
      },
    });
    return name;
  }
  const base = link("world", "base", zero);
  let chest = base;
  const heights = [0.32, 0.085, 0.265, 0.255, 0.085, 0.08];
  [X, Y, Y, Y, X, Z].forEach((axis, i) => {
    chest = link(
      chest,
      "torso_" + i,
      [0, 0, heights[i]],
      axis,
      [0, -0.36, 0.75, -0.39, 0, 0][i],
      [
        [-0.4, 0.4],
        [-0.9, 0.7],
        [-0.2, 1.55],
        [-0.9, 0.9],
        [-0.4, 0.4],
        [-1.6, 1.6],
      ][i],
    );
  });
  const neck = link(chest, "head_0", [0, 0, 0.255], Z);
  const head = link(neck, "head_1", [0, 0, 0.075], Y, 0.34, [-0.65, 1.1]);
  const sides = [
    ["left", "l", 1],
    ["right", "r", -1],
  ];
  const upperArm = 0.285,
    forearm = 0.235;
  for (const [side, id, s] of sides) {
    link(
      base,
      "wheel_" + id,
      [0, s * 0.238, 0.115],
      [0, -1, 0],
      0,
      null,
      side + "_wheel",
    );
    let last = chest;
    const offsets = [
      [0, s * 0.223, 0.135],
      [0, s * 0.065, 0],
      [0, 0, -0.09],
      [0, 0, 0.09 - upperArm],
      [0, 0, -0.095],
      [0, 0, 0.095 - forearm],
      [0, 0, -0.055],
    ];
    [Y, X, Z, Y, Z, Y, Z].forEach((axis, i) => {
      last = link(
        last,
        side + "_arm_" + i,
        offsets[i],
        axis,
        [-0.21, 0.09 * s, 0, -1.16, 0, -0.09, 0][i],
        i === 3 ? [-2.4, 0.05] : [-2.6, 2.6],
      );
    });
    const palm = link(last, side + "_BH03", [0, 0, -0.075]);
    const swivel = link(
      palm,
      side + "_yaw",
      [0, -s * 0.047, -0.045],
      Z,
      0,
      [-1.1, 1.1],
    );
    for (const [f, x] of [
      ["f1", -0.024],
      ["f2", 0.024],
      ["thumb", 0],
    ]) {
      const thumb = f === "thumb";
      link(
        thumb ? swivel : palm,
        side + "_" + f + "_flex",
        thumb ? [0, 0, -0.015] : [x, s * 0.041, -0.068],
        [thumb ? s : -s, 0, 0],
        0,
        [-0.42, 0.45],
      );
    }
    const jaw = link(
      last,
      "EE_BODY_" + id.toUpperCase(),
      [0, 0, -0.075],
      null,
      0,
      null,
      null,
      false,
      "jaw",
    );
    for (const n of [1, 2])
      link(
        jaw,
        "gripper_finger_" + id + n,
        [0, n === 1 ? -0.01 : 0.01, -0.045],
        Y,
        0,
        n === 1 ? [-0.05, 0] : [0, 0.05],
        "gripper_finger_" + id + n,
        true,
      );
  }

  const rig = mechanism(links),
    b = rig.bodies;
  const station = new T.Group();
  rig.world.add(station);
  function material(color, metalness = 0.18, roughness = 0.38, glow = 0) {
    return new T.MeshStandardMaterial({
      color,
      metalness,
      roughness,
      emissive: glow,
    });
  }
  const shell = material(0xecf3ff),
    dark = material(0x20304a),
    rubber = material(0x121c2a, 0, 0.75),
    trim = material(0x8094ab, 0.72, 0.26),
    blue = material(0x0955db, 0.34, 0.28),
    light = material(0x6ceaff, 0.2, 0.24, 0x0cbfff),
    orange = material(0xff7b24),
    floor = material(0x304459, 0.05, 0.77);
  function mesh(parent, geo, mat, pos) {
    const m = new T.Mesh(geo, mat);
    m.position.fromArray(pos);
    m.castShadow = m.receiveShadow = true;
    parent.add(m);
    return m;
  }
  function box(parent, mat, pos, w, d, h, r = 0.012) {
    return mesh(parent, new RoundedBoxGeometry(w, d, h, 2, r), mat, pos);
  }
  function disk(parent, mat, pos, r, h, axis = Z) {
    const m = mesh(parent, new T.CylinderGeometry(r, r, h, 32), mat, pos);
    m.quaternion.setFromUnitVectors(
      new T.Vector3(...Y),
      new T.Vector3(...axis),
    );
    return m;
  }
  function bearing(parent, r, axis = Y, s = 1) {
    disk(parent, dark, zero, r, r * 1.67, axis);
    const offset = (k) => axis.map((x) => x * k * r * s);
    disk(parent, trim, offset(0.84), r * 0.83, r * 0.11, axis);
    disk(parent, blue, offset(0.91), r * 0.68, r * 0.07, axis);
    disk(parent, shell, offset(0.96), r * 0.37, r * 0.08, axis);
  }
  function lens(parent, pos, axis) {
    disk(parent, trim, pos, 0.022, 0.012, axis);
    disk(
      parent,
      rubber,
      pos.map((x, i) => x + axis[i] * 0.007),
      0.018,
      0.006,
      axis,
    );
    disk(
      parent,
      light,
      pos.map((x, i) => x + axis[i] * 0.011),
      0.009,
      0.004,
      axis,
    );
  }
  box(b.base, dark, [0, 0, 0.141], 0.59, 0.408, 0.183, 0.055);
  box(b.base, shell, [0, 0, 0.249], 0.6, 0.46, 0.107, 0.043);
  box(b.base, blue, [0, 0, 0.205], 0.594, 0.45, 0.036);
  box(b.base, rubber, [0.299, 0, 0.242], 0.014, 0.322, 0.057);
  box(b.base, light, [0.307, 0, 0.241], 0.005, 0.232, 0.009);
  disk(b.base, dark, [0, 0, 0.308], 0.151, 0.041);
  for (const [side, id, s] of sides) {
    const wheel = b["wheel_" + id];
    disk(wheel, rubber, zero, 0.115, 0.069, Y);
    disk(wheel, trim, [0, s * 0.034, 0], 0.089, 0.014, Y);
    disk(wheel, dark, [0, s * 0.041, 0], 0.074, 0.012, Y);
    disk(wheel, blue, [0, s * 0.048, 0], 0.034, 0.007, Y);
    for (let i = 0; i < 6; i++) {
      const a = (i * Math.PI) / 3;
      disk(
        wheel,
        shell,
        [0.052 * Math.cos(a), s * 0.048, 0.052 * Math.sin(a)],
        0.007,
        0.005,
        Y,
      );
    }
    for (const x of [-0.234, 0.234])
      disk(b.base, rubber, [x, s * 0.159, 0.05], 0.05, 0.04, Y);
    for (let j = 0; j < 5; j++)
      box(
        b.base,
        dark,
        [-0.207 + j * 0.024, s * 0.229, 0.252],
        0.012,
        0.005,
        0.036,
      );
  }
  disk(b.torso_0, trim, [0, 0, 0.045], 0.091, 0.09);
  for (const i of [1, 2, 3]) {
    const body = b["torso_" + i],
      h = heights[i + 1];
    bearing(body, 0.085);
    if (i < 3) {
      box(body, shell, [0, 0, h / 2], 0.134, 0.153, h - 0.018, 0.033);
      box(body, blue, [0, 0.077, h / 2], 0.051, 0.008, 0.108);
      box(body, dark, [-0.066, 0, h / 2], 0.015, 0.075, 0.142);
    }
  }
  disk(b.torso_4, dark, [0, 0, 0.032], 0.101, 0.099);
  disk(b.torso_4, blue, [0, 0, 0.072], 0.114, 0.016);
  box(b[chest], shell, [0, 0, 0.121], 0.247, 0.372, 0.232, 0.055);
  box(b[chest], dark, [0.124, 0, 0.138], 0.018, 0.238, 0.098, 0.009);
  for (let j = 0; j < 6; j++)
    box(
      b[chest],
      j < 4 ? trim : light,
      [0.135, 0.066 - j * 0.026, 0.14],
      0.009,
      0.013,
      0.044,
    );
  disk(b[neck], dark, [0, 0, 0.032], 0.063, 0.105);
  disk(b[neck], trim, [0, 0, 0.021], 0.071, 0.024);
  box(b[head], shell, [0.01, 0, 0], 0.169, 0.267, 0.134, 0.043);
  box(b[head], rubber, [0.081, 0, 0], 0.048, 0.247, 0.104, 0.024);
  for (const s of [-1, 1]) lens(b[head], [0.105, s * 0.069, 0], X);
  box(b[head], light, [0.106, 0, 0.003], 0.008, 0.048, 0.009);
  const cameras = {
    head: {
      body: head,
      pos: [0.118, 0, 0],
      quat: [0.5, 0.5, -0.5, -0.5],
      fov: 66,
    },
  };
  for (const [side, id, s] of sides) {
    const arm = (i) => b[side + "_arm_" + i];
    bearing(arm(0), 0.082, Y, s);
    disk(arm(1), trim, [0, 0, -0.054], 0.056, 0.11);
    for (const [i, h] of [
      [2, upperArm - 0.09],
      [4, forearm - 0.095],
    ]) {
      const r = i === 2 ? 0.064 : 0.056;
      disk(arm(i), blue, zero, r, 0.036);
      box(
        arm(i),
        shell,
        [0, 0, -h * 0.45],
        r * 1.86,
        r * 1.87,
        h * 0.86,
        0.033,
      );
      box(arm(i), trim, [0, s * r * 0.935, -h * 0.46], 0.038, 0.005, h * 0.42);
    }
    bearing(arm(3), 0.066, Y, s);
    bearing(arm(5), 0.049, Y, s);
    disk(arm(6), dark, [0, 0, -0.015], 0.045, 0.064);
    disk(arm(6), blue, [0, 0, -0.039], 0.046, 0.018);
    const palm = b[side + "_BH03"];
    box(palm, shell, [0, 0, -0.016], 0.096, 0.107, 0.092, 0.019);
    box(palm, dark, [0, 0, -0.055], 0.089, 0.103, 0.031);
    lens(palm, [0, 0, -0.071], [0, 0, -1]);
    cameras[side] = {
      body: palm.name,
      pos: [0, 0, -0.084],
      quat: [Math.SQRT1_2, 0, 0, Math.SQRT1_2],
      fov: 104,
    };
    disk(b[side + "_yaw"], blue, zero, 0.022, 0.037);
    for (const f of ["f1", "f2", "thumb"]) {
      const finger = b[side + "_" + f + "_flex"],
        sign = f === "thumb" ? -s : s;
      disk(finger, trim, zero, 0.014, 0.034, X);
      box(finger, shell, [0, 0, -0.039], 0.031, 0.024, 0.068, 0.009);
      box(finger, dark, [0, -sign * 0.004, -0.079], 0.032, 0.026, 0.045, 0.009);
      box(finger, blue, [0, -sign * 0.016, -0.081], 0.027, 0.007, 0.031);
    }
    const jaw = b["EE_BODY_" + id.toUpperCase()];
    box(jaw, dark, zero, 0.084, 0.15, 0.061);
    box(jaw, blue, [0, 0, 0.015], 0.086, 0.151, 0.014);
    for (const n of [1, 2]) {
      const finger = b["gripper_finger_" + id + n];
      box(finger, trim, [0, 0, -0.035], 0.038, 0.016, 0.102);
      box(
        finger,
        rubber,
        [0, n === 1 ? 0.008 : -0.008, -0.063],
        0.039,
        0.004,
        0.045,
      );
    }
  }

  // Fixture is independent of the mobile base.
  mesh(rig.world, new T.PlaneGeometry(40, 40), floor, zero).castShadow = false;
  const grid = new T.GridHelper(20, 80, 0x7591ab, 0x485d72);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.0005;
  rig.world.add(grid);
  station.position.set(0.635, -0.22, 0);
  for (const x of [-0.288, 0.288])
    for (const y of [-0.55, 0.55]) {
      box(station, trim, [x, y, 0.337], 0.054, 0.054, 0.674);
      box(station, rubber, [x, y, 0.039], 0.066, 0.066, 0.078);
    }
  box(station, dark, [0, 0, 0.65], 0.662, 1.19, 0.072);
  box(station, material(0xd8a475), [0, 0, 0.702], 0.727, 1.26, 0.052);
  box(station, blue, [-0.146, 0.133, 0.731], 0.38, 0.78, 0.006);
  for (let i = 0; i < 3; i++) {
    box(station, dark, [-0.129, 0.329 - i * 0.191, 0.741], 0.165, 0.135, 0.017);
    disk(
      station,
      i === 1 ? blue : orange,
      [-0.129, 0.329 - i * 0.191, 0.782],
      0.05,
      0.071,
    );
    disk(station, trim, [-0.129, 0.329 - i * 0.191, 0.817], 0.036, 0.007);
  }
  const printer = new T.Group();
  station.add(printer);
  printer.position.set(0.131, -0.317, 0.728);
  for (const z of [0.054, 0.504])
    box(printer, dark, [0, 0, z], 0.451, 0.453, 0.103);
  for (const x of [-0.2, 0.2])
    for (const y of [-0.201, 0.201])
      box(printer, trim, [x, y, 0.28], 0.04, 0.04, 0.438);
  box(printer, dark, [0.2, 0, 0.271], 0.035, 0.407, 0.394);
  box(printer, trim, [0, 0, 0.159], 0.347, 0.346, 0.018);
  box(printer, blue, [0, 0, 0.209], 0.142, 0.124, 0.091);
  box(printer, trim, [0, 0, 0.384], 0.032, 0.432, 0.028);
  box(printer, shell, [0, 0.043, 0.36], 0.085, 0.091, 0.099);
  disk(printer, orange, [0, 0.043, 0.299], 0.019, 0.026);
  box(printer, light, [-0.226, 0, 0.498], 0.012, 0.28, 0.008);
  for (const y of [-0.111, 0.111]) {
    disk(printer, y < 0 ? orange : blue, [0, y, 0.644], 0.095, 0.078, Y);
    for (const s of [-1, 1]) {
      const flange = mesh(
        printer,
        new T.TorusGeometry(0.098, 0.008, 8, 40),
        trim,
        [0, y + s * 0.044, 0.644],
      );
      flange.rotation.x = Math.PI / 2;
      for (const a of [0, Math.PI / 3, -Math.PI / 3]) {
        box(
          printer,
          trim,
          [0, y + s * 0.044, 0.644],
          0.192,
          0.009,
          0.014,
        ).rotation.y = a;
      }
    }
    disk(printer, dark, [0, y, 0.644], 0.036, 0.105, Y);
  }
  return { rig, station, cameras };
}
