import { display } from "./workcell.js";
import { grip, sample } from "./motion.js";
const $ = (id) => document.getElementById(id);
const deg = 180 / Math.PI;

export function stationMode(pauseLab, local, start) {
  let controls,
    loading = false;
  $("enterCell").hidden = false;
  if (local) {
    $("variant").textContent = "本机模组 · RB-Y1";
    $("cellNote").textContent =
      "本机外置几何与虚拟相机。选配和姿态不写入训练快照。";
    $("tool").options[0].text = "BH-03i · 三指手";
    $("tool").options[1].text = "RB-Y1 · 平行二指";
    $("bench").options[0].text = "X1C 工位";
  }
  function toggle(on) {
    document.body.classList.toggle("inCell", on);
    $("lab").hidden = on;
    $("cell").hidden = !on;
    if (on) pauseLab();
    else controls?.stop();
    scrollTo(0, 0);
    // Reflow the existing training chart and camera after returning from a hidden main.
    if (!on) window.dispatchEvent(new Event("resize"));
  }
  $("toLab").onclick = () => toggle(false);
  $("enterCell").onclick = async () => {
    toggle(true);
    if (controls || loading) return;
    loading = true;
    $("loading").textContent = local ? "正在装载本机模组…" : "正在初始化整机…";
    $("cell").querySelector("article").inert = true;
    try {
      let buffer;
      if (local) {
        const r = await fetch("/api/workcell", {
          method: "POST",
          headers: { "X-Studio": "1" },
        });
        if (!r.ok) throw Error("Workcell unavailable");
        buffer = await r.arrayBuffer();
      }
      controls = panel(await display($("stage"), buffer), local);
      $("loading").hidden = true;
      $("cellError").hidden = true;
      $("cell").querySelector("article").inert = false;
    } catch (e) {
      console.warn(e);
      toggle(false);
      $("cellError").hidden = false;
      $("cellError").textContent = local
        ? "请检查外置模组和 WebGL 2。仍可使用移载训练。"
        : "请使用支持 WebGL 2 和 gzip 解压的新版浏览器。仍可使用移载训练。";
    } finally {
      loading = false;
    }
  };
  if (start) $("enterCell").click();
}

function panel(view, local) {
  const { rig } = view;
  let q = { ...rig.home },
    bank = 0,
    current = "full",
    inputs = [],
    time = 0,
    raf,
    manual = false;
  const tool = () => $("tool").value;
  const btns = [...$("banks").children];
  const sides = ["left", "right"];
  const side = () => sides[bank % 2];
  const views = [...document.querySelectorAll("[data-view]")];
  function focus(name) {
    current = name;
    $("eyes").value = ["left", "right", "head"].includes(name) ? name : "";
    $("tip").textContent = $("eyes").value
      ? "随动视角 · 虚拟投影"
      : "拖动旋转 · 滚轮缩放";
    for (const b of views) b.classList.toggle("on", b.dataset.view === name);
    view.focus(name);
  }
  for (const b of views) b.onclick = () => focus(b.dataset.view);
  $("eyes").onchange = () => focus($("eyes").value || "full");
  function paint() {
    view.show(q, tool(), $("bench").value === "cell");
    $("pose").textContent =
      "X " +
      q.x.toFixed(2) +
      " m   Y " +
      q.y.toFixed(2) +
      " m   航向 " +
      Math.round(q.heading * deg) +
      "°";
    for (const update of inputs) update();
    $("demoTrack").value = time;
    $("demoTime").textContent = manual
      ? "手动调节"
      : time.toFixed(2) + " / 12 s";
    $("phaseCell").textContent = manual
      ? "播放将从初始姿态开始"
      : time === 0
        ? "初始姿态"
        : time < 2.6
          ? "驶向工位"
          : time < 4.3
            ? "转向 · 展臂"
            : time < 7.2
              ? "双手收放 · 抬腕"
              : time < 9.4
                ? "回正 · 收臂"
                : time < 12
                  ? "退回"
                  : "完成";
  }
  function stop() {
    cancelAnimationFrame(raf);
    raf = null;
    $("demo").textContent = "▶ 整机联动";
    held.clear();
    for (const b of drive) b.classList.remove("on");
  }
  function edit(fn) {
    stop();
    manual = true;
    time = 0;
    fn();
    paint();
  }
  function slider(name, label, jaw = false) {
    const joint = rig.joints[name],
      k = jaw ? 2000 : deg;
    const el = document.createElement("label"),
      output = document.createElement("output");
    el.innerHTML = '<div class="pair"><span></span></div><input type="range">';
    const range = el.lastChild;
    el.firstChild.firstChild.textContent = label;
    el.firstChild.append(output);
    range.id = "axis-" + name;
    range.min = joint.limits[0] * k;
    range.max = joint.limits[1] * k;
    range.step = "any";
    range.oninput = () =>
      edit(() => {
        q[name] = Math.min(
          joint.limits[1],
          Math.max(joint.limits[0], +range.value / k),
        );
        if (jaw) q[name.slice(0, -1) + "1"] = -q[name];
      });
    inputs.push(() => {
      range.value = q[name] * k;
      output.textContent =
        (Math.abs(q[name] * k) < 0.05 ? 0 : q[name] * k).toFixed(1) +
        (jaw ? " mm" : "°");
    });
    $("sliders").append(el);
  }
  function group(i) {
    bank = i;
    btns.forEach((b, j) => b.classList.toggle("on", i === j));
    inputs = [];
    $("sliders").replaceChildren();
    $("gripAll").hidden = i < 4 || tool() === "jaw";
    if (i >= 4 && tool() === "jaw") {
      slider("gripper_finger_" + side()[0] + "2", "双指总行程", true);
    } else if (i >= 4) {
      ["yaw", "thumb_flex", "f1_flex", "f2_flex"].forEach((k, j) =>
        slider(
          side() + "_" + k,
          ["拇指转盘", "拇指屈伸", "第一指屈伸", "第二指屈伸"][j],
        ),
      );
    } else {
      const prefix = i === 0 ? "torso" : i === 1 ? "head" : side() + "_arm";
      const labels =
        i === 0
          ? [
              "底部侧倾",
              "下腰俯仰",
              "腰部折叠",
              "上腰俯仰",
              "胸部侧倾",
              "腰身回转",
            ]
          : i === 1
            ? ["水平转动", "俯仰"]
            : [
                "肩部俯仰",
                "肩部侧摆",
                "上臂旋转",
                "肘部屈伸",
                "前臂旋转",
                "腕部俯仰",
                "腕部旋转",
              ];
      labels.forEach((label, j) => slider(prefix + "_" + j, label));
    }
    paint();
  }
  btns.forEach((b, i) => (b.onclick = () => group(i)));
  [...$("gripAll").children].forEach(
    (b, i) => (b.onclick = () => edit(() => grip(q, side(), i))),
  );
  function configure() {
    const bh = tool() === "bh";
    $("jointCount").textContent = bh ? "30 轴 + 底盘" : "24 路 + 底盘";
    $("toolNote").textContent = bh
      ? "双侧掌心单目 · 每手三指屈伸与拇指转盘。"
      : (local ? "SDK " : "") + "双侧夹爪 · 每手两指对向联动。";
    for (const opt of [...$("eyes").options].slice(2)) opt.disabled = !bh;
    group(bank);
    focus(!bh && sides.includes(current) ? "full" : current);
  }
  $("tool").onchange = configure;
  $("bench").onchange = () => {
    paint();
    focus($("bench").value === "cell" ? "full" : "robot");
  };
  $("homePose").onclick = () => {
    stop();
    time = 0;
    manual = false;
    q = { ...rig.home };
    paint();
    focus($("bench").value === "cell" ? "full" : "robot");
  };
  function seek(t) {
    manual = false;
    time = t;
    q = sample(rig, t);
    paint();
  }
  $("demoTrack").oninput = () => {
    stop();
    seek(+$("demoTrack").value);
  };
  $("demo").onclick = () => {
    if (raf && !held.size) return stop();
    stop();
    if (manual || time >= 12) seek(0);
    const start = performance.now() - time * 1000;
    $("demo").textContent = "Ⅱ 暂停";
    function tick(now) {
      seek(Math.max(0, Math.min(12, (now - start) / 1000)));
      if (time >= 12) stop();
      else raf = requestAnimationFrame(tick);
    }
    raf = requestAnimationFrame(tick);
  };
  const held = new Set(),
    drive = [...document.querySelectorAll("[data-key]")];
  function press(key) {
    if (held.has(key)) return;
    const start = !held.size;
    if (start) stop();
    held.add(key);
    drive.find((b) => b.dataset.key === key).classList.add("on");
    if (!start) return;
    manual = true;
    time = 0;
    let last = performance.now();
    function step(dt) {
      rig.move(
        q,
        0.32 * dt * (held.has("w") - held.has("s")),
        0.91 * dt * (held.has("a") - held.has("d")),
      );
      paint();
    }
    step(0.1);
    function tick(t) {
      step(Math.min(0.12, Math.max(0, t - last) / 1000));
      last = t;
      raf = requestAnimationFrame(tick);
    }
    raf = requestAnimationFrame(tick);
  }
  function release(key) {
    if (!held.delete(key)) return;
    drive.find((b) => b.dataset.key === key).classList.remove("on");
    if (!held.size) stop();
  }
  for (const b of drive) {
    const key = b.dataset.key;
    b.onpointerdown = (e) => {
      b.setPointerCapture(e.pointerId);
      press(key);
    };
    b.onlostpointercapture =
      b.onpointerup =
      b.onpointercancel =
        () => release(key);
    b.onclick = (e) => {
      if (e.detail === 0) {
        press(key);
        release(key);
      }
    };
  }
  window.addEventListener("keydown", (e) => {
    const key = e.key.toLowerCase();
    if (
      $("cell").hidden ||
      e.metaKey ||
      e.ctrlKey ||
      e.altKey ||
      !["w", "a", "s", "d"].includes(key)
    )
      return;
    e.preventDefault();
    if (!e.repeat) press(key);
  });
  window.addEventListener("keyup", (e) => release(e.key.toLowerCase()));
  window.addEventListener("blur", stop);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) stop();
  });
  configure();
  return { stop };
}
