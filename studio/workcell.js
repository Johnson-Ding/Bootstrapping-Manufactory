import * as T from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { RoomEnvironment } from "three/addons/environments/RoomEnvironment.js";
import { publicCell } from "./public_cell.js";
import { mechanism, quat, vec } from "./motion.js";

export function readPack(buffer) {
  const header = new DataView(buffer);
  if (header.getUint32(0) !== 0x52424331) throw Error("Unsupported pack");
  const size = header.getUint32(4, true);
  const data = JSON.parse(
    new TextDecoder().decode(new Uint8Array(buffer, 8, size)),
  );
  const rig = mechanism(data.links),
    station = new T.Group();
  rig.world.add(station);
  const materials = {};
  for (const [key, [rgb, m, r, glass, light]] of Object.entries(
    data.materials,
  )) {
    const color = new T.Color(...rgb);
    materials[key] = new T.MeshStandardMaterial({
      color,
      metalness: m,
      roughness: r,
      emissive: light ? color : 0,
      emissiveIntensity: light,
      transparent: !!glass,
      opacity: glass ? 1 - 0.81 * glass : 1,
      depthWrite: !glass,
      side: glass ? T.DoubleSide : T.FrontSide,
    });
  }
  let offset = size + 8;
  for (const [body, key, n, count] of data.parts) {
    const geo = new T.BufferGeometry();
    const values = new T.InterleavedBuffer(
      new Float32Array(buffer, offset, n * 6),
      6,
    );
    geo.setAttribute(
      "position",
      new T.InterleavedBufferAttribute(values, 3, 0),
    );
    geo.setAttribute("normal", new T.InterleavedBufferAttribute(values, 3, 3));
    offset += n * 24;
    geo.setIndex(
      new T.BufferAttribute(new Uint32Array(buffer, offset, count), 1),
    );
    offset += count * 4;
    const mesh = new T.Mesh(geo, materials[key]);
    if (key === "Factory epoxy") mesh.material.envMapIntensity = 0.12;
    mesh.receiveShadow = true;
    mesh.castShadow = body !== "room" && !materials[key].transparent;
    (body === "room"
      ? rig.world
      : body === "station"
        ? station
        : rig.bodies[body]
    ).add(mesh);
  }
  if (offset !== buffer.byteLength) throw Error("Incomplete workcell");
  return { rig, station, cameras: data.cameras };
}

export async function display(el, buffer) {
  const { rig, station, cameras } = buffer
    ? readPack(buffer)
    : await publicCell();
  const scene = new T.Scene();
  scene.add(rig.world);
  scene.background = new T.Color(0x101d2d);
  scene.fog = new T.Fog(scene.background, 3.6, 8.5);
  // A soft grounding shadow follows the chassis between the drive wheels.
  const fade = document.createElement("canvas");
  fade.width = fade.height = 128;
  const ctx = fade.getContext("2d");
  const shade = ctx.createRadialGradient(64, 64, 8, 64, 64, 64);
  shade.addColorStop(0, "rgba(0,5,16,.8)");
  shade.addColorStop(0.64, "rgba(0,5,16,.48)");
  shade.addColorStop(1, "rgba(0,5,16,0)");
  ctx.fillStyle = shade;
  ctx.fillRect(0, 0, 128, 128);
  const contact = new T.Mesh(
    new T.PlaneGeometry(1.2, 1),
    new T.MeshBasicMaterial({
      map: new T.CanvasTexture(fade),
      transparent: true,
      depthWrite: false,
    }),
  );
  contact.position.set(0.04, 0, 0.001);
  rig.bodies.base.add(contact);
  const renderer = new T.WebGLRenderer({ antialias: true });
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = T.PCFSoftShadowMap;
  renderer.toneMapping = T.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.6));
  el.prepend(renderer.domElement);
  const pmrem = new T.PMREMGenerator(renderer);
  const room = new RoomEnvironment();
  scene.environment = pmrem.fromScene(room, 0.04).texture;
  scene.environmentIntensity = 0.42;
  room.dispose();
  pmrem.dispose();
  const sun = new T.DirectionalLight(0xffead2, 2.3);
  sun.position.set(-1, 2.4, 4);
  sun.castShadow = true;
  const mapSize = !buffer && el.clientWidth < 600 ? 1024 : 2048;
  sun.shadow.mapSize.set(mapSize, mapSize);
  Object.assign(sun.shadow.camera, {
    left: -2,
    right: 2,
    top: 2,
    bottom: -2,
    near: 0.1,
    far: 9,
  });
  sun.shadow.normalBias = 0.0015;
  sun.shadow.bias = -0.00015;
  const edge = new T.DirectionalLight(0x91ccff, 2.6);
  edge.position.set(0.35, -2, 0.94);
  scene.add(sun, edge, new T.HemisphereLight(0xe4f5ff, 0x8493a2, 0.62));
  const camera = new T.PerspectiveCamera(37, 1, 0.008, 50);
  camera.up.set(0, 0, 1);
  const orbit = new OrbitControls(camera, renderer.domElement);
  orbit.minDistance = 0.13;
  orbit.maxDistance = 5;
  orbit.maxPolarAngle = Math.PI * 0.495;
  const onboard = {};
  for (const [name, def] of Object.entries(cameras)) {
    const cam = (onboard[name] = new T.PerspectiveCamera(
      def.fov,
      4 / 3,
      0.009,
      20,
    ));
    cam.position.copy(vec(def.pos));
    cam.quaternion.copy(quat(def.quat));
    rig.bodies[def.body].add(cam);
  }
  let tracked = null,
    view = "full",
    tool = "bh";
  function draw() {
    if (!el.clientWidth) return;
    renderer.render(scene, onboard[view] || camera);
  }
  orbit.addEventListener("change", draw);
  function focus(name) {
    tracked = null;
    view = name;
    orbit.enabled = !onboard[view];
    if (orbit.enabled) {
      const base = rig.bodies.base.getWorldPosition(new T.Vector3());
      const near = name === "L" || name === "R";
      if (near) {
        const wrist =
          tool === "bh"
            ? name === "L"
              ? "left_BH03"
              : "right_BH03"
            : "EE_BODY_" + name;
        tracked = rig.bodies[wrist];
        orbit.target.copy(tracked.getWorldPosition(new T.Vector3()));
        camera.position
          .copy(orbit.target)
          .addScaledVector(
            vec([0.28, name === "L" ? 0.32 : -0.32, 0.16]),
            Math.max(1, 1 / camera.aspect),
          );
      } else {
        if (name === "robot") tracked = rig.bodies.base;
        orbit.target
          .copy(base)
          .add(vec(name === "robot" ? [0.18, 0, 0.72] : [0.73, 0.04, 0.76]));
        const dist =
          name === "robot"
            ? buffer || !station.visible
              ? [1.82, 1.73, 0.72]
              : [0.89, 2.5, 0.89]
            : name === "top"
              ? [0.01, 0.02, 3.45]
              : buffer
                ? [0.34, 2.63, 1.04]
                : [1.38, 2.092, 1.35];
        camera.position
          .copy(orbit.target)
          .addScaledVector(
            vec(dist),
            Math.max(1, (name === "full" ? 1.37 : 1.12) / camera.aspect),
          );
      }
      orbit.update();
    }
    draw();
  }
  function resize() {
    const w = el.clientWidth,
      h = el.clientHeight;
    if (!w || !h) return;
    for (const cam of [camera, ...Object.values(onboard)]) {
      cam.aspect = w / h;
      cam.updateProjectionMatrix();
    }
    renderer.setSize(w, h);
    focus(view);
  }
  new ResizeObserver(resize).observe(el);
  function show(q, choice, bench) {
    tool = choice;
    station.visible = bench;
    const before = tracked?.getWorldPosition(new T.Vector3());
    rig.apply(q, choice);
    if (before) {
      const change = tracked.getWorldPosition(new T.Vector3()).sub(before);
      orbit.target.add(change);
      camera.position.add(change);
    }
    draw();
  }
  rig.apply(rig.home, tool);
  resize();
  return { rig, focus, show };
}
