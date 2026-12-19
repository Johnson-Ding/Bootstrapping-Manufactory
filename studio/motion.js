import * as T from "three";

export const vec = (a) => new T.Vector3().fromArray(a);
export const quat = ([w, x, y, z]) => new T.Quaternion(x, y, z, w);

// MJCF body and joint coordinates stay in the native +X-forward, Z-up frame.
export function mechanism(links) {
  const world = new T.Group(),
    drive = new T.Group();
  world.add(drive);
  const bodies = { world: drive },
    joints = {},
    home = { x: -0.57, y: -0.26, heading: 0 };
  const transforms = [];
  for (const link of links) {
    const { name, parent, joint } = link;
    const body = (bodies[name] = new T.Group());
    body.name = name;
    bodies[parent].add(body);
    const origin = vec(link.pos),
      rest = quat(link.quat);
    body.position.copy(origin);
    body.quaternion.copy(rest);
    if (!joint) continue;
    joints[joint.name] = joint;
    home[joint.name] = joint.home;
    const axis = vec(joint.axis),
      pivot = vec(joint.pivot);
    const rotation = new T.Quaternion(),
      delta = new T.Vector3();
    transforms.push((q) => {
      const angle = q[joint.name] - joint.ref;
      if (joint.slide) {
        body.position
          .copy(origin)
          .addScaledVector(delta.copy(axis).applyQuaternion(rest), angle);
      } else {
        rotation.setFromAxisAngle(axis, angle);
        body.quaternion.copy(rest).multiply(rotation);
        // Rotation about a nonzero local anchor (thumb and finger hinges).
        delta
          .copy(pivot)
          .applyQuaternion(rotation)
          .sub(pivot)
          .applyQuaternion(rest);
        body.position.copy(origin).sub(delta);
      }
    });
  }
  const [axle, halfTrack, radius] = bodies.wheel_l.position.toArray();
  function move(q, distance, turn) {
    const a = q.heading,
      b = a + turn;
    // Integrate the centre of the drive axle, not the offset body origin.
    const length =
      Math.abs(turn) < 1e-9
        ? distance
        : (distance * Math.sin(turn / 2)) / (turn / 2);
    q.x += length * Math.cos((a + b) / 2) + axle * (Math.cos(a) - Math.cos(b));
    q.y += length * Math.sin((a + b) / 2) + axle * (Math.sin(a) - Math.sin(b));
    q.heading = b;
    q.left_wheel -= (distance - halfTrack * turn) / radius;
    q.right_wheel -= (distance + halfTrack * turn) / radius;
  }
  function apply(q, tool) {
    drive.position.set(q.x, q.y, 0);
    drive.rotation.z = q.heading;
    for (const transform of transforms) transform(q);
    for (const link of links) {
      if (link.tool === "jaw") bodies[link.name].visible = tool === "jaw";
      if (link.name.endsWith("_BH03"))
        bodies[link.name].visible = tool === "bh";
    }
    world.updateMatrixWorld(true);
  }
  return { world, bodies, joints, home, move, apply };
}

export function grip(q, side, amount) {
  for (const f of ["f1", "f2", "thumb"])
    q[side + "_" + f + "_flex"] = -0.18 + 0.46 * amount;
  q["gripper_finger_" + side[0] + "1"] = -0.05 * (1 - amount);
  q["gripper_finger_" + side[0] + "2"] = 0.05 * (1 - amount);
}

// Deterministic motion study. No input to training, a physics engine or a device.
export function sample(rig, t) {
  const q = { ...rig.home };
  const ramp = (a, b) => {
    const f = T.MathUtils.clamp((t - a) / (b - a), 0, 1);
    return f * f * (3 - 2 * f);
  };
  const reach = ramp(1.4, 4.2) - ramp(6.5, 8.8);
  const lean = ramp(0.8, 3.6) - ramp(6.8, 9.4);
  rig.move(q, 0.24 * (ramp(0, 2.6) - ramp(9.4, 12)), 0);
  rig.move(q, 0, 0.28 * (ramp(2.6, 4.3) - ramp(7.7, 9.4)));
  [0.055, 0.18, -0.29, 0.16, -0.09, -0.4].forEach(
    (v, i) => (q["torso_" + i] += v * lean),
  );
  q.head_0 += 0.34 * lean;
  q.head_1 -= 0.46 * reach;
  for (const side of ["left", "right"]) {
    const s = side === "left" ? 1 : -1;
    const lift = ramp(4.1, 5.7) - ramp(5.8, 7.2);
    [
      -0.22 - 0.16 * lift,
      0.19 * s,
      -0.14 * s,
      0.02 - 0.15 * lift,
      0.35 * s,
      0.18,
      0.48 * s,
    ].forEach((v, i) => (q[side + "_arm_" + i] += v * reach));
    q[side + "_arm_0"] -= 0.17 * (ramp(0.1, 1.65) - ramp(10, 11.6));
    q[side + "_yaw"] = 0.55 * s * reach;
    const close = ramp(3.8, 4.9) - ramp(6, 7.1);
    grip(q, side, close);
    for (const f of ["f1", "f2", "thumb"]) q[side + "_" + f + "_flex"] *= reach;
    for (const n of [1, 2]) q["gripper_finger_" + side[0] + n] *= reach;
  }
  return q;
}
