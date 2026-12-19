const template = HTML_TEMPLATE.replace(
  "</html>",
  () => "<script>" + document.currentScript.textContent + "</script></html>",
);
import { stationMode } from "./station.js";
import { scene } from "./scene.js";
import {
  baseline,
  initial,
  predict,
  fit,
  execute,
  judge,
  compare,
} from "./engine.js";
import proof from "./grip.json";
const $ = (id) => document.getElementById(id),
  names = ["Real2Sim", "调试台", "沙盒训练", "配对复测", "Sim2Real"],
  reasons = {
    ok: "工件已入位",
    miss: "超出夹持范围",
    over: "超过工件耐压上限",
    off: "落点超出公差",
    slip: "摩擦力不足，工件滑脱",
  };
const preset = { chassis: "rb", hand: "bh", camera: "wrist" };
const catalog = {
  chassis: { rb: "RB-Y1 参考 · 轮式双臂", leg: "轮足双臂 · 概念机" },
  hand: { bh: "BH-03i · 三指手", jaw: "平行二指夹爪" },
  camera: { wrist: "头部 + 双腕相机", head: "仅头部相机" },
};
let rev = 0,
  rigMode = false,
  clock,
  jobId = 0,
  expanded = false;
const jobs = [];
function model(c) {
  return [
    c.chassis === "rb" ? "RB-Y1" : "轮足双臂",
    c.hand === "bh" ? "BH-03i" : "2F",
    c.camera === "wrist" ? "3 CAM" : "1 CAM",
  ].join(" · ");
}
function config() {
  $("details").inert = false;
  $("model").textContent = model(c) + "　/　示意";
  $("config").innerHTML =
    '<div class="pair"><b>硬件选配</b><button id="inspect">N1 仿真回放 ↗</button></div><details id="options"><summary>' +
    model(c) +
    "</summary>" +
    Object.keys(catalog)
      .map(
        (k, i) =>
          "<div>" +
          ["移动底盘", "末端工具", "相机配置"][i] +
          '</div><select aria-label="' +
          k +
          '" id="' +
          k +
          '">' +
          Object.entries(catalog[k])
            .map(([v, n]) => '<option value="' + v + '">' + n + "</option>")
            .join("") +
          "</select>",
      )
      .join("") +
    '<div id="impact"></div><button id="switch" class="primary wide">应用并新建实验</button><button class="wide" id="undo">取消预览</button></details>';
  const options = $("options");
  let pending;
  function propose(key) {
    pending = Object.fromEntries(
      Object.keys(catalog).map((k) => [k, $(k).value]),
    );
    const diff = Object.keys(catalog).filter((k) => pending[k] !== c[k]);
    $("details").inert = !!diff.length;
    $("switch").disabled = !diff.length;
    $("impact").innerHTML =
      "<p>" +
      (pending.hand === "jaw"
        ? "二指示意上限 14 N，容差 ±10 mm。"
        : "三指示意上限 24 N，容差 ±16 mm。") +
      "底盘与相机只影响展示。" +
      (diff.length
        ? "<br>正在预览，曲线仍属旧配置。应用后新建空白实验，原训练按旧配置继续。"
        : "") +
      "</p>";
    view.configure?.(pending);
    if (key) view.focus?.(key === "hand" ? 1 : 0);
  }
  function reset() {
    for (const k in catalog) {
      $(k).value = c[k];
      $(k).onchange = () => propose(k);
    }
    propose();
  }
  reset();
  options.ontoggle = () => {
    if (!options.open && !rigMode && options.isConnected) reset();
  };
  $("undo").onclick = () => {
    reset();
    options.open = false;
    view.focus?.(0);
  };
  $("switch").onclick = () => {
    archive();
    c = { ...c, ...pending };
    rev++;
    labels = [];
    w = null;
    rows = [];
    real = [];
    target = c.hand === "jaw" ? 13 : 15;
    frame = 56;
    page(1);
    toast("已切换配置，原实验可在进程管理中恢复");
  };
  $("inspect").disabled = !view.replay;
  $("inspect").onclick = () => {
    pause();
    rigMode = true;
    $("details").inert = false;
    $("details").innerHTML =
      "<h2>N1 · Grip–01</h2><p>公开工位原始几何。使用右手抓取预置方块，切换两段脚本观察相同时间点。</p>" +
      pair("执行器", "14 路") +
      pair("工件", "60 g") +
      pair("首次接触", "313 ms") +
      pair("抬升", "1000 ms") +
      buttons("loss", "提前松手 · 1184 ms") +
      buttons("held", "保持夹持 · 1499 ms") +
      "<p>只读回放，不改变当前硬件与训练任务。播放速度约 0.5×。</p>";
    for (const id of ["loss", "held"])
      $(id).onclick = () => {
        $("script").value = id === "loss" ? "release" : "hold";
        $("event").click();
      };
    $("options").hidden = true;
    $("transport").hidden = true;
    $("rigbar").hidden = false;
    $("inspect").disabled = true;
    $("model").textContent = "N1-Public-01 / BH-03i";
    $("badge").textContent = "独立回放";
    refreshRig();
    view.focus(0);
  };
}
function stopRig() {
  clearInterval(clock);
  $("watch").textContent = "播放";
  clock = null;
}
function refreshRig() {
  let ms = view.replay($("script").value, +$("scrub").value);
  $("stamp").textContent = ms + " ms";
  $("sensor").textContent = "MuJoCo · 60 g";
  $("reason").textContent =
    ms >= 1184 && $("script").value === "release"
      ? "失去夹持"
      : ms >= 1499
        ? "达到持稳"
        : ms >= 1000
          ? "抬升"
          : ms >= 485
            ? "夹持"
            : "接近";
}
$("watch").onclick = () => {
  if (clock) return stopRig();
  if (+$("scrub").value === 112) $("scrub").value = 0;
  $("watch").textContent = "暂停";
  clock = setInterval(() => {
    $("scrub").stepUp();
    refreshRig();
    if (+$("scrub").value === 112) stopRig();
  }, 40);
};
$("scrub").oninput = () => {
  stopRig();
  refreshRig();
};
$("script").onchange = () => {
  stopRig();
  refreshRig();
};
$("event").onclick = () => {
  stopRig();
  $("scrub").value = $("script").value === "hold" ? 76 : 60;
  refreshRig();
  view.focus(1);
};
$("exitRig").onclick = () => {
  page(tab);
  view.focus(0);
};
function archive() {
  if (!labels.length && !real.length && !w) return;
  jobs.push({
    id: ++jobId,
    c,
    labels: [...labels],
    w,
    rows,
    real: [...real],
    target,
    status: "已存档",
  });
  paint();
}
function paint() {
  $("tasks").innerHTML =
    '<details id="history" ' +
    (expanded ? "open" : "") +
    "><summary>训练进程　" +
    jobs.filter((j) => j.status === "运行中").length +
    " 运行中　·　" +
    jobs.length +
    ' 条记录</summary><small>本机会话 · 进度为已复测工况数。关闭窗口前请打开结果并导出。</small><div id="list"></div></details>';
  $("history").ontoggle = (e) => {
    if (e.target.isConnected) expanded = e.target.open;
  };
  for (const j of [...jobs].reverse()) {
    const div = document.createElement("div");
    div.id = "job" + j.id;
    div.className = "row";
    div.innerHTML =
      "<b>#" +
      j.id +
      "　" +
      model(j.c) +
      "</b><span>" +
      j.c.mass +
      "g · " +
      j.target +
      ' N</span><progress max="48" value="' +
      j.rows.length +
      '"></progress><span>' +
      j.rows.length +
      "/48　" +
      j.status +
      "</span>";
    const action = (name, fn) => {
      const b = document.createElement("button");
      b.textContent = name;
      b.onclick = fn;
      div.append(b);
    };
    if (j.worker) {
      action(j.status === "运行中" ? "暂停" : "继续", () => {
        const pause = j.status === "运行中";
        j.status = pause ? "已暂停" : "运行中";
        j.worker.postMessage({ pause });
        paint();
      });
      action("取消", () => {
        j.worker.terminate();
        j.worker = null;
        j.status = "已取消";
        paint();
      });
    } else if (j.status === "已取消" || j.status === "启动失败")
      action("重新训练", () => launch(j));
    else
      action("打开实验", () => {
        archive();
        rev++;
        c = j.c;
        labels = [...j.labels];
        real = [...j.real];
        w = j.w;
        rows = j.rows;
        target = j.target;
        frame = 180;
        page(w ? 3 : 2);
      });
    $("list").append(div);
  }
}
function launch(source) {
  const j = {
    id: ++jobId,
    c: source.c,
    labels: [...source.labels],
    target: source.target,
    real: [...(source.real || [])],
    rows: [],
    status: "运行中",
    rev: ++rev,
  };
  jobs.push(j);
  expanded = true;
  function fail() {
    j.worker?.terminate();
    j.worker = null;
    j.status = "启动失败";
    paint();
  }
  try {
    const url = URL.createObjectURL(
      new Blob([WORKER_CODE], { type: "text/javascript" }),
    );
    const worker = (j.worker = new Worker(url));
    URL.revokeObjectURL(url);
    worker.onmessage = ({ data }) => {
      if (!j.worker) return;
      j.rows.push(data.row);
      if (j.rows.length === 48) {
        worker.terminate();
        j.worker = null;
        j.status = "已完成";
        j.w = fit(j.labels);
        if (j.rev === rev) {
          w = j.w;
          rows = j.rows;
          toast("训练完成，可进入配对复测");
        }
        if (j.rev === rev && tab === 2 && !rigMode && !$("options").open) {
          w = j.w;
          rows = j.rows;
          frame = 180;
          page(3);
        }
      }
      if (j.worker) {
        const div = $("job" + j.id);
        div.querySelector("progress").value = j.rows.length;
        div.querySelector("progress+span").textContent =
          j.rows.length + "/48　" + j.status;
      } else paint();
    };
    worker.onerror = fail;
    worker.postMessage({ c: j.c, labels: j.labels, i: 0 });
    paint();
  } catch {
    fail();
  }
}

let c = { ...initial, ...preset },
  labels = [],
  w = null,
  rows = [],
  tab = 1,
  frame = 56,
  fs,
  result,
  active = "base",
  playing = false,
  target = 15,
  timer,
  real = [],
  view,
  custom = null;
try {
  view = scene($("canvas"));
} catch {
  $("mode").textContent = "2D · 兼容视图";
  $("cams").hidden = true;
  $("canvas").innerHTML =
    '<canvas id="flat" width="900" height="460"></canvas>';
  const g = $("flat").getContext("2d");
  view = {
    path() {},
    show(p) {
      g.clearRect(0, 0, 900, 460);
      g.fillStyle = "#fff";
      g.fillRect(70, 360, 760, 25);
      g.fillStyle = "#a9cdf8";
      g.fillRect(613, 350, 90, 10);
      g.fillStyle = "#f88322";
      g.fillRect(415 + p.z * 800, 280 - p.h * 800, 70, 80);
      g.fillStyle = "#19497e";
      g.fillRect(400 + p.x * 800, 200 - p.y * 800, 100, 45);
      for (let j of [-1, 1])
        g.fillRect(
          440 + p.x * 800 + j * (70 - 25 * p.grip),
          240 - p.y * 800,
          20,
          84,
        );
    },
  };
}
function toast(t) {
  $("msg").textContent = t;
  clearTimeout(timer);
  timer = setTimeout(() => ($("msg").textContent = ""), 3100);
}
const buttons = (id, t, primary = false) =>
  '<button id="' +
  id +
  '" class="wide ' +
  (primary ? "primary" : "") +
  '">' +
  t +
  "</button>";
const pair = (a, b) =>
  '<div class="pair line"><span>' + a + "</span><b>" + b + "</b></div>";
function slider(k, name, v, l, h, unit) {
  return (
    '<label><div class="pair">' +
    name +
    '<output id="o' +
    k +
    '">' +
    v +
    " " +
    unit +
    '</output></div><input type="range" id="' +
    k +
    '" min="' +
    l +
    '" max="' +
    h +
    '" value="' +
    v +
    '" aria-label="' +
    name +
    '"></label>'
  );
}
const params = [
  ["mass", "工件质量", 100, 600, "g"],
  ["mu", "摩擦系数 × 100", 18, 65, ""],
  ["offset", "上料横向偏差", -25, 25, "mm"],
  ["limit", "夹持力上限", 8, 24, "N"],
];
let raf;
function pause() {
  cancelAnimationFrame(raf);
  playing = false;
  $("play").textContent = "▶";
}
function draw() {
  const p = fs[frame];
  view.show(p);
  $("seek").value = frame;
  $("clock").textContent = p.t.toFixed(2) + " / 6.00 s";
  $("sensor").textContent =
    p.f.toFixed(1) + " N　" + Math.round(p.h * 1000) + " mm";
  $("reason").innerHTML =
    frame >= result.i
      ? '<b class="' +
        (result.pass ? "green" : "") +
        '">' +
        reasons[result.why] +
        "</b>"
      : ["接近工件", "闭合手指", "抬升", "水平搬运", "下降", "释放", "撤腕"][
          [0.85, 1.5, 2.4, 3.9, 4.85, 5.3, 7].findIndex((t) => t > p.t)
        ];
  const a = $("timeline"),
    g = a.getContext("2d"),
    b = (a.width = a.clientWidth * 2);
  a.height = 114;
  g.fillStyle = "#f5f9fd";
  g.fillRect(0, 0, b, 114);
  for (let [k, v, col] of [
    ["f", 24, "#1267ed"],
    ["h", 0.24, "#dd781a"],
  ]) {
    g.beginPath();
    fs.forEach((o, i) => g.lineTo((b * i) / 300, 107 - (96 * o[k]) / v));
    g.strokeStyle = col;
    g.lineWidth = 3;
    g.stroke();
  }
  g.fillStyle = result.pass ? "#149376" : "#ea5725";
  g.fillRect((b * result.i) / 300, 0, 3, 114);
  g.fillStyle = "#0c2849";
  g.fillRect((b * frame) / 300, 0, 4, 114);
}
function run() {
  pause();
  const env = custom || c,
    f =
      active === "label"
        ? target
        : predict(active === "next" ? w : baseline, env);
  fs = execute(env, f);
  result = judge(fs, env);
  view.path(fs);
  $("badge").textContent =
    { base: "基线 v0", next: "候选 v1", label: "纠错预演" }[active] +
    "　·　" +
    f.toFixed(2) +
    " N" +
    (custom ? "　/ 复测样本" : "");
  $("jump").textContent = result.pass ? "查看落点" : "定位首错";
  draw();
}
function go(i) {
  pause();
  frame = Math.max(0, Math.min(300, i));
  draw();
}
$("play").onclick = () => {
  if (playing) return pause();
  if (frame === 300) frame = 0;
  playing = true;
  $("play").textContent = "Ⅱ";
  let last = performance.now(),
    at = frame;
  function tick(t) {
    if (!playing) return;
    at += Math.max(0, t - last) * 0.05 * +$("speed").value;
    last = t;
    frame = Math.min(300, Math.floor(at));
    draw();
    if (frame === 300) pause();
    else raf = requestAnimationFrame(tick);
  }
  raf = requestAnimationFrame(tick);
};
$("seek").oninput = (e) => go(+e.target.value);
$("timeline").onclick = (e) =>
  go(Math.round((e.offsetX / e.target.clientWidth) * 300));
$("back").onclick = () => go(frame - 1);
$("forward").onclick = () => go(frame + 1);
$("jump").onclick = () => go(result.i);
Array.from($("cams").children).forEach(
  (el, i) => (el.onclick = () => view.focus(i)),
);
window.addEventListener("resize", () => (rigMode ? refreshRig() : draw()));
const stats = (key, t) => {
  let n = rows.filter((r) => r[key].pass).length;
  return (
    pair(t, n + " / " + rows.length) +
    '<div class="bar"><div style="width:' +
    (n / rows.length) * 100 +
    '%"></div></div>'
  );
};
function page(i) {
  if (rigMode) {
    stopRig();
    rigMode = false;
    $("details").hidden = false;
    $("transport").hidden = false;
    $("rigbar").hidden = true;
    view.focus(0);
  }
  config();
  tab = i;
  $("stepInfo").textContent =
    names[i] +
    "　·　" +
    [
      "调整参数并确认，建立一组新工况。",
      "定位首错，修改夹持力并记录纠错。",
      "训练使用本机浏览器。进程栏可暂停或取消复测。",
      w
        ? "切换策略，比较同一时刻的表现。"
        : "先完成一次训练，再比较基线与候选。",
      "选择工况，记录设备实测结果。页面只回放仿真，不控制设备。",
    ][i];
  custom = null;
  active = w && i >= 3 ? "next" : "base";
  run();
  $("tabs").innerHTML = names
    .map(
      (t, j) =>
        '<button class="' + (j === i ? "on" : "") + '">' + t + "</button>",
    )
    .join("");
  Array.from($("tabs").children).forEach(
    (b, j) =>
      (b.onclick = () => {
        page(j);
        if (innerWidth <= 850) $("details").scrollIntoView({ block: "start" });
      }),
  );
  const extra = (k, title, where) => {
    const b = document.createElement("button");
    b.textContent = title;
    b.id = k;
    b.onclick = () => feature(k, title);
    $("tabs").insertBefore(b, where);
  };
  extra("standard", "数据标准", $("tabs").firstChild);
  extra("cases", "测试用例", $("tabs").children[4]);
  extra("deploy", "部署", null);
  const el = $("details"),
    btn = buttons;
  if (!i) {
    el.innerHTML =
      "<h2>还原现场条件</h2><p>手动录入现场参数。确认后冻结这一组工况，作为基线与复测的共同起点。</p>" +
      params.map(([k, n, l, h, u]) => slider(k, n, c[k], l, h, u)).join("") +
      "<p>更改工况会开启新一轮，清空当前纠错和复测记录。请先导出需保留的快照。</p>" +
      btn("apply", "确认工况，进入调试台 →", true) +
      btn("contact", "联系与配置链接 ↗");
    $("contact").onclick = contactDialog;
    for (const [k, n, l, h, u] of params)
      $(k).oninput = () => ($("o" + k).textContent = $(k).value + " " + u);
    $("apply").onclick = () => {
      let nc = {
        ...c,
        ...Object.fromEntries(params.map(([k]) => [k, +$(k).value])),
      };
      if (JSON.stringify(c) !== JSON.stringify(nc)) {
        archive();
        rev++;
        c = nc;
        w = null;
        labels = [];
        rows = [];
        real = [];
      }
      frame = 50;
      page(1);
    };
  } else if (i === 1) {
    el.innerHTML =
      '<h2>从第一次失手开始</h2><div class="note ' +
      (result.pass ? "" : "warn") +
      '"><b>' +
      fs[result.i].t.toFixed(2) +
      " s　" +
      reasons[result.why] +
      "</b><p>" +
      {
        over: "减小夹持力，避免压坏工件。",
        miss: "先修正上料位置。增加力无法解决错位。",
        off: "请调整落点。当前策略只学习夹持力。",
        slip: "试着提高夹持力，再看能否保持到释放。",
        ok: "检查周围工况是否也能通过。",
      }[result.why] +
      "</p></div>" +
      pair("工件质量", c.mass + " g") +
      pair("摩擦系数", c.mu / 100) +
      pair("耐压上限", c.limit + " N") +
      slider(
        "force",
        "示教夹持力",
        target,
        2,
        c.hand === "jaw" ? 14 : 24,
        "N",
      ) +
      '<div id="trial"></div>' +
      btn("try", "预演纠错动作") +
      btn("add", "记录纠错，进入训练 →", true) +
      btn("reset", "回看基线");
    function preview() {
      active = "label";
      target = +$("force").value;
      $("oforce").textContent = target + " N";
      run();
      $("trial").textContent = "预演 · " + reasons[result.why];
      $("add").disabled = !result.pass;
    }
    $("force").oninput = preview;
    $("try").onclick = () => {
      preview();
      frame = 0;
      $("play").click();
    };
    $("reset").onclick = () => page(1);
    $("add").onclick = () => {
      preview();
      if (labels.length >= 1000) return toast("已达到本轮样本上限");
      if (!result.pass) return toast("预演未通过，请调整工况或夹持力");
      rev++;
      if (w) archive();
      labels.push({ mass: c.mass, force: target });
      w = null;
      rows = [];
      real = real.filter((l) => l.includes(",v0,"));
      page(2);
    };
  } else if (i === 2) {
    el.innerHTML =
      "<h2>用纠错样本更新策略</h2><p>在本机 Worker 中拟合质量到夹持力的线性策略。只运行内置代码，关闭页面即停止。</p>" +
      pair("父版本", "v0 · [8.5, 2]") +
      pair("纠错样本", labels.length + " 条") +
      pair("拟合方式", "岭回归 · λ 0.08") +
      '<div class="note">' +
      (labels.length
        ? labels
            .slice(-4)
            .map((a) => a.mass + " g　→　" + a.force + " N")
            .join("<br>")
        : "请在调试台记录一条纠错。") +
      "</div>" +
      btn("train", "训练并运行 48 组配对复测", true) +
      btn("more", "返回调试台") +
      "<p>每次从基线重新拟合全部样本。复测仅用于开发，不能代替独立盲测。</p>";
    $("train").disabled = !labels.length;
    $("more").onclick = () => page(1);
    $("train").onclick = () => {
      launch({
        c,
        labels,
        real: real.filter((l) => l.includes(",v0,")),
        target: labels.at(-1).force,
      });
      $("train").disabled = true;
    };
  } else if (i === 3 && !w) {
    el.innerHTML =
      "<h2>尚未生成候选策略</h2><p>先记录一次纠错动作并训练，才能比较两个版本。</p>" +
      btn("start", "继续实验 →", true);
    $("start").onclick = () => page(labels.length ? 2 : 1);
  } else if (i === 3) {
    const count = (a, b) =>
      rows.filter((r) => r.base.pass === a && r.next.pass === b).length;
    el.innerHTML =
      "<h2>同一工况，两版策略</h2>" +
      stats("base", "基线 v0") +
      stats("next", "候选 v1") +
      pair("修复 / 退化", count(false, true) + " / " + count(true, false)) +
      pair("候选参数", w.map((x) => x.toFixed(3)).join(" , ")) +
      '<p>4 档质量 × 4 档摩擦 × 3 个偏移。选择任一工况，切换版本查看相同时间点。</p><select style="width:100%" id="case">' +
      rows
        .map(
          ({ env, next }, j) =>
            '<option value="' +
            j +
            '">#' +
            (j + 1) +
            "　" +
            env.mass +
            "g / μ " +
            env.mu / 100 +
            " / " +
            env.offset +
            "mm · " +
            reasons[next.why] +
            "</option>",
        )
        .join("") +
      '</select><div class="row"><button class="wide" id="v0">基线 v0</button><button class="wide" id="v1">候选 v1</button></div>' +
      btn("real", "录入实机复测 →", true);
    function replay(a) {
      custom = rows[+$("case").value].env;
      active = a;
      run();
      $("v0").classList.toggle("on", a === "base");
      $("v1").classList.toggle("on", a === "next");
    }
    $("case").onchange = () => replay(active);
    $("v0").onclick = () => replay("base");
    $("v1").onclick = () => replay("next");
    $("real").onclick = () => {
      const n = $("case").value;
      page(4);
      $("realcase").value = n;
      $("realcase").onchange();
    };
    replay("next");
  } else {
    const cases = w ? rows : compare(c, baseline);
    el.innerHTML =
      "<h2>实机复测</h2><p>" +
      (w
        ? "对照仿真结果，登记同一工况的实机表现。"
        : "可以先记录基线。完成训练后可选择候选策略。") +
      '</p><label>复测工况<select id="realcase">' +
      cases
        .map(
          ({ env }, j) =>
            '<option value="' +
            j +
            '">#' +
            (j + 1) +
            "　" +
            env.mass +
            " g · μ " +
            env.mu / 100 +
            " · " +
            env.offset +
            " mm</option>",
        )
        .join("") +
      '</select></label><label>策略版本<select id="version"><option value="v0">基线 v0</option>' +
      (w ? '<option selected value="v1">候选 v1</option>' : "") +
      '</select></label><div class="note" id="simstate"></div><b>实机结果</b><div id="outcomes"><button id="pass">自主通过</button><button id="fail">失败</button><button id="assist">人工介入</button></div><div id="counts" role="status"></div><details><summary>批量录入 CSV</summary><p>每行填写工况号、版本和结果，例如 1,v0,pass。结果可填 pass、fail、assist。导入会替换当前清单。</p><textarea aria-label="实机记录" id="csv"></textarea>' +
      btn("record", "校验并替换") +
      "</details>" +
      btn("exportReal", "导出本轮快照") +
      (w ? "" : btn("toTrain", "前往训练 →", true));
    const outcomes = { pass: "自主通过", fail: "失败", assist: "人工介入" };
    function update() {
      const idx = +$("realcase").value,
        v = $("version").value,
        r = cases[idx],
        key = idx + 1 + "," + v + ",";
      custom = r.env;
      active = v === "v0" ? "base" : "next";
      run();
      $("simstate").textContent = "仿真判定 · " + reasons[r[active].why];
      const current = real.find((l) => l.startsWith(key))?.split(",")[2];
      for (const [id, n] of Object.entries(outcomes)) {
        $(id).classList.toggle("on", id === current);
        $(id).onclick = () => {
          real = real.filter((l) => !l.startsWith(key));
          if (current !== id) real.push(key + id);
          update();
          toast(current === id ? "已撤销" : "已登记 · " + n);
        };
      }
      $("counts").innerHTML =
        "<small>" +
        (current
          ? "已登记，重复点击可撤销。"
          : "尚未登记，点击结果即可记录。") +
        "关闭前请保存快照。</small>" +
        (w ? ["v0", "v1"] : ["v0"])
          .map((k) => {
            const a = real.filter((l) => l.includes("," + k + ","));
            return (
              pair(
                k + " 自主通过 / 总数",
                a.length
                  ? a.filter((l) => l.endsWith("pass")).length +
                      " / " +
                      a.length
                  : "未实测",
              ) + pair("人工介入", a.filter((l) => l.endsWith("assist")).length)
            );
          })
          .join("");
      $("csv").value = real.join("\n");
    }
    $("version").onchange = $("realcase").onchange = update;
    $("exportReal").onclick = () => $("save").click();
    if (!w) $("toTrain").onclick = () => page(labels.length ? 2 : 1);
    $("record").onclick = () => {
      try {
        const a = validate(
          $("csv").value.trim().split(/\r?\n/).filter(Boolean),
        );
        if (!w && a.some((l) => l.includes(",v1,"))) throw Error();
        real = a;
        update();
        toast("已替换复测记录");
      } catch {
        toast("工况号、策略或结果有误，或同一工况重复");
      }
    };
    update();
  }
}
function validate(a) {
  if (
    !Array.isArray(a) ||
    a.some(
      (l) =>
        typeof l !== "string" ||
        !/^([1-9]|[1-3]\d|4[0-8]),v[01],(pass|fail|assist)$/.test(l),
    ) ||
    new Set(a.map((l) => l.split(",").slice(0, 2).join())).size !== a.length
  )
    throw Error();
  return a;
}
function snapshot() {
  return {
    schema: "lab.2",
    c,
    labels,
    w,
    rows,
    real,
    frame,
    tab,
    target,
    active,
    custom,
    frames: fs,
  };
}
$("save").onclick = () => {
  const a = document.createElement("a");
  a.href = URL.createObjectURL(
    new Blob([JSON.stringify(snapshot())], { type: "application/json" }),
  );
  a.download = "transfer-lab.json";
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
};
$("open").onclick = () => $("file").click();
$("file").onchange = async (e) => {
  try {
    const file = e.target.files[0];
    if (file.size > 2e6) throw Error();
    const a = JSON.parse(await file.text()),
      check = (v, l, h) => Number.isInteger(v) && v >= l && v <= h;
    if (
      !["lab.1", "lab.2"].includes(a.schema) ||
      !a.c ||
      !Object.keys(catalog).every(
        (k) =>
          a.c[k] === undefined ||
          (typeof a.c[k] === "string" && Object.hasOwn(catalog[k], a.c[k])),
      ) ||
      !params.every(([k, n, l, h]) => check(a.c[k], l, h)) ||
      !check(a.frame, 0, 300) ||
      !check(a.target, 2, a.c.hand === "jaw" ? 14 : 24) ||
      !check(a.tab, 0, 4) ||
      !Array.isArray(a.labels) ||
      a.labels.length > 1000 ||
      a.labels.some(
        (l) =>
          l.mass !== a.c.mass ||
          !check(l.force, 2, a.c.hand === "jaw" ? 14 : 24) ||
          !judge(execute(a.c, l.force), a.c).pass,
      ) ||
      (a.w &&
        (!a.labels.length ||
          JSON.stringify(fit(a.labels)) !== JSON.stringify(a.w))) ||
      (!a.w && a.real.some((l) => l.includes(",v1,")))
    )
      throw Error();
    validate(a.real);
    archive();
    rev++;
    real = validate(a.real);
    c = { ...preset, chassis: "leg", camera: "head", ...a.c };
    labels = a.labels;
    w = a.w;
    target = a.target;
    rows = w ? compare(c, w) : [];
    frame = a.frame;
    page(a.tab);
    if (a.tab === 1 && a.active === "label")
      $("force").dispatchEvent(new Event("input"));
    if (a.tab === 4) {
      $("realcase").selectedIndex = Math.max(
        0,
        (w ? rows : compare(c, baseline)).findIndex(
          (r) => JSON.stringify(r.env) === JSON.stringify(a.custom),
        ),
      );
      $("version").value = w && a.active === "next" ? "v1" : "v0";
      $("version").onchange();
    }
    if (a.tab === 3 && w) {
      $("case").selectedIndex = Math.max(
        0,
        rows.findIndex(
          (r) => JSON.stringify(r.env) === JSON.stringify(a.custom),
        ),
      );
      $(a.active === "base" ? "v0" : "v1").click();
    }
    toast("已按参数重新计算");
  } catch {
    toast("快照格式或策略不匹配");
  } finally {
    e.target.value = "";
  }
};
page(1);

const { hold, release } = proof.results;
$("proof").innerHTML =
  "<summary>独立复核　/　N1 Grip–01　·　MuJoCo " +
  proof.engine +
  "　·　查看脚本实跑记录</summary><p>这两条记录来自另一个公开工位。右手预夹 60 g 工件，按时钟控制 14 个执行器，记录封存后再由独立裁判回放。上方沙盒不参与判分。</p>" +
  pair("提前释放 · 失败", release.marks_ms.loss + " ms 失去夹持") +
  pair("保持夹持 · 通过", hold.marks_ms.hold + " ms 达到持稳") +
  "<p>两条脚本均在 " +
  hold.marks_ms.lift +
  " ms 达到抬升要求。仅用于回归检查。在项目根目录复跑</p><code>uv run --frozen python -m studio.verify_grip</code>";

paint();

function enableCell(local = false) {
  if (!view.replay) {
    $("cellError").hidden = false;
    $("cellError").textContent = "整机视图需要 WebGL 2。当前使用二维移载训练。";
    return;
  }
  const start = !location.hash && !document.querySelector('meta[name="studio-deployment"]');
  stationMode(
    () => {
      pause();
      stopRig();
    },
    local,
    start,
  );
}
if (document.querySelector('meta[name="studio-local"]')) {
  $("skillDownload").hidden = false;
  $("resources").hidden = false;
  $("location").textContent = "本机 HTTP";
  const notice = (t) => ($("notice").textContent = t);
  async function api(path, body) {
    const r = await fetch(
      "/api/" + path,
      path === "status"
        ? {}
        : {
            method: "POST",
            headers: { "X-Studio": "1" },
            body: body && JSON.stringify(body),
          },
    );
    if (!r.ok)
      throw Error(
        r.status === 409
          ? "复核正在运行"
          : "操作失败，请检查本机服务与 Python 依赖",
      );
    return r.json();
  }
  api("status")
    .then((info) => {
      enableCell(info.workcell);
      $("host").textContent =
        "Python " + info.python + " · " + (info.full ? "MuJoCo" : "Skill");
      $("compute").textContent = info.full
        ? "本机复跑 N1 正反例"
        : "本机合成轨迹判分";
    })
    .catch((e) => {
      notice(e.message);
      enableCell();
    });
  $("compute").onclick = async () => {
    const b = $("compute");
    b.disabled = true;
    notice("正在运行本机复核，当前训练不受影响…");
    try {
      const r = await api("check");
      notice(
        r.results
          ? "N1 · 保持夹持通过，提前松手失败 · " +
              r.results.release.marks_ms.loss +
              " ms 失持"
          : "合成判分完成 · " + JSON.stringify(r),
      );
    } catch (e) {
      notice(e.message);
    } finally {
      b.disabled = false;
    }
  };
  $("persist").onclick = async () => {
    try {
      await api("save", snapshot());
      notice("当前实验已保存至 ~/.manufactory/studio/latest.json");
    } catch (e) {
      notice(e.message);
    }
  };
  $("recover").onclick = async () => {
    try {
      const a = await api("load");
      if (!a) return notice("尚无本机快照");
      await $("file").onchange({
        target: { files: [new File([JSON.stringify(a)], "local.json")] },
      });
      notice($("msg").textContent);
    } catch (e) {
      notice(e.message);
    }
  };
} else {
  if (location.protocol === "https:" || location.protocol === "http:") {
    $("skillDownload").hidden = false;
  }
  enableCell();
}

$("closeFeature").onclick = () => $("feature").close();
function feature(k, title) {
  pause();
  const el = $("bodyFeature"),
    dlg = $("feature");
  $("headingFeature").textContent = title;
  const act = (text, fn, main = false) => {
    const b = document.createElement("button");
    b.className = "wide" + (main ? " primary" : "");
    b.textContent = text;
    b.onclick = () => {
      dlg.close();
      fn();
    };
    el.append(b);
  };
  if (k === "standard") {
    el.innerHTML =
      "<small>MANUFACTORY / lab.2</small><p>当前工位的快照格式。载入时校验工况与示教，重新计算策略和仿真结果。</p>" +
      pair("硬件 c", model(c)) +
      pair("工况 mass / mu / offset / limit", "g · 摩擦系数 × 100 · mm · N") +
      pair("示教 labels", labels.length + " 条 · mass / force") +
      pair("策略 w", w ? "候选 · 两个系数" : "基线") +
      pair("轨迹 frames", "301 帧 · 50 Hz · s / m / N") +
      pair("实机 real", real.length + " 条 · 工况,版本,结果") +
      "<p>实机结果为外部登记。快照包含当前实验数据，请按需分享。</p>";
    act("导出当前数据 JSON", () => $("save").click(), true);
    act("载入并校验 JSON", () => $("open").click());
  } else if (k === "cases") {
    el.innerHTML =
      "<p>按任务选择测试。公开工位脚本和移载开发集分别判分。</p>" +
      pair("N1 · 提前松手", "1184 ms 失持") +
      pair("N1 · 保持夹持", "1499 ms 持稳");
    if (view.replay)
      for (const [name, id] of [
        ["查看失持关键帧", "loss"],
        ["查看持稳关键帧", "held"],
      ])
        act(name, () => {
          if (!rigMode) $("inspect").click();
          $(id).click();
          $("viewport").scrollIntoView({ block: "center" });
        });
    if (!$("resources").hidden)
      act(
        $("compute").textContent,
        () => {
          $("compute").click();
          $("resources").scrollIntoView({ block: "center" });
        },
        true,
      );
    el.insertAdjacentHTML(
      "beforeend",
      "<p>工件移载 · 4 档质量 × 4 档摩擦 × 3 个偏移，共 48 组。</p>",
    );
    act(
      w
        ? "查看配对结果"
        : labels.length
          ? "进入沙盒训练"
          : "先在调试台记录纠错",
      () => page(w ? 3 : labels.length ? 2 : 1),
    );
  } else {
    el.innerHTML =
      "<small>LOCAL / SIMULATION</small><p>生成可独立打开的 HTML。启动时自动加载当前硬件、工况和策略，只在本机浏览器运行。</p>" +
      pair("配置", model(c)) +
      pair("策略", w ? "候选 v1" : "基线 v0") +
      pair("内含示教", labels.length + " 条") +
      '<div class="note">不包含实机记录和进程历史。部署目标是本地仿真，不向设备发送指令。</div>';
    act("导出本地部署包 HTML", makeDeployment, true);
    act("进入 Sim2Real 登记实测", () => page(4));
  }
  dlg.showModal();
}
function makeDeployment() {
  const cfg = {
    ...snapshot(),
    real: [],
    tab: w ? 3 : 1,
    active: w ? "next" : "base",
    custom: null,
    frame: 56,
    frames: [],
    rows: [],
  };
  const html = template.replace(
    "<head>",
    () =>
      '<head><meta name="studio-deployment" content="' +
      encodeURIComponent(JSON.stringify(cfg)) +
      '">',
  );
  const a = document.createElement("a");
  a.download = "Manufactory-local.html";
  a.href = URL.createObjectURL(
    new Blob([html], { type: "text/html;charset=utf-8" }),
  );
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 2000);
}
const deployment = document.querySelector('meta[name="studio-deployment"]');
if (deployment) {
  const raw = decodeURIComponent(deployment.content);
  deployment.remove();
  $("file").onchange({ target: { files: [new File([raw], "deploy.json")] } });
  $("location").textContent = "本地部署";
}

$("training").href = "data:application/zip;base64," + TRAIN_ZIP;
const recipient = "dingjizheng817@gmail.com";
function contactDialog() {
  pause();
  $("headingFeature").textContent = "联系与配置链接";
  const key = "manufactory.contact.v1";
  $("bodyFeature").innerHTML =
    `<p>留一个方便联系的方式，或粘贴可分享的工位配置链接。本机保存不会发送资料。请勿填写密码或访问令牌。</p><p>收件人　<strong>${recipient}</strong></p>
 <label>邮箱、微信或电话<input id="reach" maxlength="120" placeholder="任选一种联系方式" autocomplete="off"></label>
 <label>配置链接<input id="resource" type="url" maxlength="1500" placeholder="https://…" autocomplete="off"></label>
 <output id="contactFeedback" role="status"></output>
 <button id="keep" class="wide">保存在本机</button>
 <div class="row" style="margin-top:10px"><button id="copyCard">复制资料</button><button class="primary" id="mailCard">打开邮件草稿</button><button id="eraseCard">清除</button></div>`;
  const out = (t) => ($("contactFeedback").textContent = t);
  try {
    const d = JSON.parse(localStorage.getItem(key));
    if (d) {
      $("reach").value = d.contact;
      $("resource").value = d.url;
    }
  } catch {}
  function read() {
    const contact = $("reach").value.trim(),
      url = $("resource").value.trim();
    if (!contact && !url) {
      out("请填写联系方式或配置链接");
      return;
    }
    if (url) {
      try {
        const a = new URL(url);
        if (
          !["https:", "http:"].includes(a.protocol) ||
          a.username ||
          a.password
        )
          throw Error();
      } catch {
        out("请使用不含账号密码的 HTTP 或 HTTPS 链接");
        return;
      }
    }
    return { contact, url };
  }
  function card(d) {
    return ["Real2Sim-Manufactory", d.contact, d.url]
      .filter(Boolean)
      .join("\n");
  }
  $("keep").onclick = () => {
    const d = read();
    if (!d) return;
    try {
      localStorage.setItem(key, JSON.stringify(d));
      out("已保存在此浏览器，尚未发送。");
    } catch {
      out("浏览器不允许保存，请复制资料。");
    }
  };
  $("copyCard").onclick = async () => {
    const d = read();
    if (!d) return;
    try {
      await navigator.clipboard.writeText(card(d));
      out("已复制，可粘贴给项目联系人。");
    } catch {
      out("复制受限，请手动复制输入框内容。");
    }
  };
  $("mailCard").onclick = () => {
    const d = read();
    if (!d) return;
    out("请在邮件应用中确认发送。若未打开，请复制资料发送至上方邮箱。");
    const link = document.createElement("a");
    link.href = "mailto:" + recipient + "?subject=Real2Sim-Manufactory&body=" + encodeURIComponent(card(d));
    link.click();
  };
  $("eraseCard").onclick = () => {
    try {
      localStorage.removeItem(key);
      $("reach").value = $("resource").value = "";
      out("已清除本机资料。");
    } catch {
      out("无法访问浏览器存储。");
    }
  };
  $("feature").showModal();
}
if (location.hash === "#contact") {
  page(0);
  contactDialog();
}
