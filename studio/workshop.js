// Original stationary display pieces in millimetres. The bench top is Z = 800.
import * as T from "three";

export function workshop(station, world, parts, paint) {
  const { box, pin, part } = parts;
  const { mat, dark, black, nickel, alloy, shell, brass, jade } = paint;
  const floor = mat(0x282f38, 0.14, 0.78);
  floor.envMapIntensity = 0.12;
  const plane = new T.Mesh(new T.PlaneGeometry(40, 40), floor);
  plane.receiveShadow = true;
  world.add(plane);
  const grid = new T.GridHelper(30, 30, 0x141921, 0x141921);
  grid.rotation.x = Math.PI / 2;
  grid.position.z = 0.0003;
  grid.material.transparent = true;
  grid.material.opacity = 0.67;
  world.add(grid);
  const timber = mat(0x76533c, 0.12, 0.61),
    steel = mat(0x68727d, 0.5, 0.44);
  box(station, timber, 797, 0, 780, 991, 2500, 40, 2);
  for (const s of [-1, 1]) {
    box(station, steel, 800, s * 1210, 723, 943, 38, 73, 2);
    box(station, steel, 800 + s * 473, 0, 725, 45, 2460, 70, 2);
    for (const t of [-1, 1]) {
      const x = 800 + s * 465,
        y = t * 1206;
      box(station, dark, x, y, 365, 57, 57, 730, 2);
      box(station, alloy, x + 27, y, 374, 5, 44, 681);
      box(station, black, x, y, 20, 64, 64, 40, 2);
    }
  }
  printer(station, parts, paint);

  const pcb = mat(0x087649, 0.26, 0.43),
    blue = mat(0x114979, 0.15, 0.43),
    red = mat(0xd31d13, 0.07, 0.42),
    gold = mat(0xb17c2e, 0.47, 0.37),
    insulation = mat(0x0f1117, 0.08, 0.75),
    cyan = mat(0x128ec0);
  function group(x, y, angle, z = 800) {
    const child = new T.Group();
    child.position.set(x / 1000, y / 1000, z / 1000);
    child.rotation.z = angle;
    station.add(child);
    return child;
  }
  function tray(x, y, angle, color, items) {
    const bin = group(x, y, angle);
    box(bin, color, 0, 0, 1.5, 180, 108, 3, 1);
    for (const s of [-1, 1]) {
      box(bin, color, 0, s * 52.5, 21, 180, 3, 42, 1);
      box(bin, color, s * 88.5, 0, 21, 3, 102, 42, 1);
    }
    for (let i = 0; i < items.length; i++) {
      const a = ((i % 3) - 1) * 46 + 6 * Math.sin(i * 4.2),
        b = (Math.floor(i / 3) - 1) * 28;
      const x = color === dark ? b * 1.18 : a,
        y = color === dark ? a * 0.6 : b;
      box(bin, items[i], x, y, 11, 18, 14, 16, 1.2, 0, 0, Math.sin(i * 2.73));
      box(bin, items[i], x, y, 19, 12, 10, 1, 0, 0, 0, Math.sin(i * 2.73));
    }
  }
  tray(862, 571, 0.8, dark, [
    gold,
    gold,
    gold,
    nickel,
    nickel,
    nickel,
    black,
    black,
    black,
  ]);
  tray(572, 801, -0.225, red, [
    gold,
    nickel,
    cyan,
    gold,
    black,
    black,
    gold,
    nickel,
    cyan,
  ]);
  function driver(x, y, angle, long) {
    const tool = group(x, y, angle, 815);
    pin(tool, blue, 0, 0, 0, 15, long ? 107 : 78, "x", long ? 24 : 10);
    for (const d of [-1, 1]) {
      pin(tool, dark, d * (long ? 48 : 31), 0, 0, 15.4, 4, "x", 12);
      pin(tool, alloy, d * (long ? 54 : 39), 0, 0, 9, 3, "x", 12);
    }
    pin(tool, nickel, long ? 117 : 77, 0, 0, 3.8, long ? 124 : 75, "x", 12);
    box(tool, alloy, long ? 182 : 119, 0, 0, 12, 7, 2.6, 1);
  }
  driver(564, 390, -0.13, false);
  driver(836, 742, 0.975, true);
  // Cable loop and connector.
  const cord = group(389, 815, -0.11, 806);
  part(cord, new T.TorusGeometry(53, 6, 8, 40), insulation, 0, 0, 0, 0, 0, 0);
  box(cord, insulation, 58, -30, 0, 10, 72, 10, 2);
  box(cord, alloy, 58, -73, 0, 14, 19, 12, 1);
  box(cord, black, 58, -86, 0, 12, 8, 6);
  function board(x, y, angle) {
    const card = group(x, y, angle);
    box(card, pcb, 0, 0, 1, 74, 42, 2, 0.8);
    box(card, nickel, -31, 0, 7, 13, 19, 10, 1);
    box(card, dark, -38, 0, 7, 1, 14, 6);
    box(card, pcb, 1, 3, 4, 26, 16, 5);
    for (let i = -5; i <= 5; i++)
      pin(card, brass, 3 + i * 4, -17, 5, 1.1, 6, "z", 6);
    for (let i = -1; i <= 1; i++) box(card, alloy, 22, 6 * i, 3, 4, 3, 2);
  }
  board(710, 635, 0.26);
  board(452, 257, -0.37);
  board(356, 358, -1.05);
  board(361, -73, 0.23);
  box(station, dark, 530, 600, 803, 21, 28, 6, 0.6, 0, 0, -0.12);
  for (let i = -1; i <= 1; i++)
    box(station, alloy, 530 + i * 4, 600, 806, 1.5, 16, 1);
  box(station, gold, 524, 474, 803, 44, 36, 6, 1.5, 0, 0, -0.15);
  box(station, brass, 488, 563, 801, 21, 2, 2, 0.5);
  for (let i = 0; i < 6; i++) {
    pin(station, nickel, 380 + i * 26, 700, 804, 2, 8, "z", 8);
    pin(station, dark, 380 + i * 26, 700, 809, 3, 2, "z", 8);
  }
  for (const [x, y] of [
    [715, 515],
    [519, 310],
    [349, 611],
    [429, 609],
    [536, 672],
    [691, 365],
    [612, 173],
    [564, 155],
    [482, 85],
    [491, -21],
    [416, 27],
    [418, 300],
    [570, 233],
    [414, -83],
    [329, 514],
    [499, 173],
  ]) {
    pin(station, nickel, x, y, 801.5, 4.2, 3, "z", 8);
    pin(station, nickel, x, y, 807, 1.65, 11, "z", 8);
  }
  // Loose actuator and upright finger specimen on brass fixtures.
  for (const [x, y, a, tall] of [
    [424, 470, -0.17, true],
    [410, 596, 0.19, false],
  ]) {
    const fixture = group(x, y, a);
    if (tall) box(fixture, gold, 0, 0, 3, 45, 36, 6, 2);
    const lift = tall ? 6 : 0;
    box(fixture, dark, 0, 0, lift + 16, 28, 34, 32, 2);
    for (const s of [-1, 1])
      box(fixture, jade, 0, s * 17.5, lift + 16, 21, 1, 17);
    if (tall) {
      pin(fixture, black, 0, 0, 40, 10, 32, "x");
      pin(fixture, brass, 16, 0, 40, 7, 2, "x");
      pin(fixture, nickel, 17, 0, 40, 4, 2, "x");
      box(fixture, shell, 0, 0, 66, 24, 18, 42, 3);
      box(fixture, shell, 0, -5, 105, 24, 18, 45, 3, 0.3);
      box(fixture, black, 0, -16, 105, 21, 3, 26, 1, 0.3);
    } else {
      box(fixture, brass, 0, 0, 37, 15, 14, 10, 1);
      pin(fixture, gold, 0, 0, 43, 5, 4);
    }
  }
  box(station, jade, 463, -184, 817, 206, 66, 34, 2);
  box(station, alloy, 553, 32, 816, 130, 60, 32, 2);
  const meter = group(477, -80, -0.34, 817);
  box(meter, shell, 0, 0, 0, 120, 90, 29, 11);
  box(meter, dark, 16, 0, 15, 67, 59, 1, 1);
  box(meter, jade, 16, 0, 16, 54, 48, 1);
  for (let i = -1; i <= 1; i++) pin(meter, brass, -33, i * 21, 15, 6, 2);
}

function printer(
  station,
  { box, pin },
  { mat, dark, black, nickel, alloy, shell, brass },
) {
  const p = new T.Group();
  p.position.set(0.9, 0.15, 0.8);
  station.add(p);
  const body = mat(0x707983, 0.49, 0.46),
    vent = mat(0x34383c, 0.22, 0.43),
    liner = mat(0x1e2531, 0.34, 0.4),
    steel = mat(0x434d5a, 0.61, 0.4);
  const glass = new T.MeshStandardMaterial({
    color: 0xc3d1da,
    metalness: 0.24,
    roughness: 0.18,
    transparent: true,
    opacity: 0.21,
    side: T.DoubleSide,
    depthWrite: false,
  });
  // Enclosed printer with an open, separately hinged front door.
  box(p, dark, 0, 0, 20, 389, 389, 40, 2);
  box(p, body, 189, 0, 236, 11, 386, 397, 1);
  for (const s of [-1, 1]) {
    box(p, body, 0, s * 189, 236, 369, 10, 397, 1);
    box(p, body, 0, s * 188, 443, 388, 12, 21, 1);
    for (const t of [-1, 1]) {
      box(p, steel, t * 183, s * 180, 238, 20, 23, 402, 1);
      pin(p, nickel, t * 156, s * 153, 243, 5, 400);
      for (const z of [54, 226, 417, 442]) {
        pin(p, dark, t * 176, s * 194, z, 2.2, 2, "y", 10);
        pin(p, alloy, t * 176, s * 195, z, 0.9, 1, "y", 6);
      }
    }
    box(p, dark, -189, s * 184, 239, 13, 21, 408, 1);
    box(p, steel, 0, s * 156, 384, 330, 15, 16, 1);
  }
  box(p, liner, 0, 0, 449, 360, 344, 8, 1);
  box(p, dark, 0, 0, 461, 387, 383, 10, 1);
  box(p, black, 0, 194, 421, 382, 1, 1.6);
  box(p, steel, 0, 194, 438, 382, 1, 1);
  for (const x of [-175, 175]) box(p, steel, x, 0, 454, 16, 348, 5);
  box(p, steel, 0, 194, 42, 378, 1, 1.8);
  for (const s of [-1, 1]) {
    box(p, steel, s * 189, 194, 235, 1, 1.4, 399);
    box(p, black, s * 182, 0, 447, 5, 375, 4);
  }
  box(p, alloy, 0, 0, 113, 291, 289, 22, 3);
  box(p, brass, 0, 0, 126, 277, 268, 4, 1);
  box(p, black, 0, 0, 130, 272, 264, 4);
  box(p, alloy, 0, 0, 384, 18, 320, 16, 1);
  box(p, shell, -18, 36, 359, 65, 61, 71, 9);
  box(p, black, -49, 36, 362, 6, 43, 44, 2);
  pin(p, brass, -18, 36, 316, 9, 17);
  const door = new T.Group();
  p.add(door);
  door.position.set(-0.196, 0.181, 0.035);
  door.rotation.z = Math.PI / 2 + 0.46;
  box(door, glass, 0, 194, 169, 4, 388, 338);
  for (const z of [0, 338]) box(door, dark, 0, 194, z, 5, 388, 4);
  box(door, dark, -5, 377, 169, 18, 12, 101, 2);
  for (const z of [45, 311]) box(door, black, 0, 0, z, 18, 20, 52, 2);

  // Feed unit: metal control enclosure, four removable colour cartridges
  // behind a smoked lid. Vents are actual slats, visible on close inspection.
  box(p, black, 0, 0, 468, 325, 376, 4, 2);
  box(p, body, 0, 0, 519, 284, 368, 100, 2);
  box(p, dark, 0, 0, 570, 285, 369, 4, 1);
  box(p, alloy, 0, 0, 575, 286, 369, 6, 1);
  for (const [x, y, z, w, h] of [
    [130, 195, 122, 66, 91],
    [69, 185, 520, 102, 65],
  ]) {
    box(p, vent, x, y, z, w, 1, h);
    for (let i = -w / 2 + 1; i < w / 2; i += 3.2)
      box(p, steel, x + i, y + 1, z, 0.9, 1, h);
    for (let j = -h / 2 + 1; j < h / 2; j += 3.2)
      box(p, alloy, x, y + 1, z + j, w, 0.65, 0.62);
  }
  for (const x of [-123, 52, 128])
    for (const z of [477, 564]) pin(p, dark, x, 184, z, 2.2, 2, "y", 10);
  for (const [i, color] of [0x899db6, 0x35764e, 0x995729, 0x357193].entries()) {
    const y = (i - 1.5) * 76;
    box(p, mat(color, 0.11, 0.52), 0, y, 629, 185, 48, 102, 2);
    for (const s of [-1, 1]) box(p, liner, 0, y + s * 26, 632, 191, 6, 108, 1);
    box(p, dark, -117, y, 593, 28, 36, 30, 2);
    box(p, alloy, -117, y, 609, 20, 14, 4, 1);
  }
  const lid = glass.clone();
  lid.opacity = 0.22;
  lid.color.set(0x52697f);
  box(p, lid, 0, 0, 632, 276, 371, 110, 1);
}
