"""Non-queued Astra calls. One writer applies accepted plans at physics boundaries."""

import json
import queue
import threading
import time
from pathlib import Path

import astra_cli


def obj(**fields):
    return dict(
        type="object",
        properties=fields,
        required=list(fields),
        additionalProperties=False,
    )


def choice(*names):
    return dict(type="string", enum=list(names))


OPS = dict(
    look=2,
    move=6,
    open=0,
    grip=1,
    oppose=1,
    carry=6,
    blade=6,
    insert=6,
    drive=2,
    support=1,
    bend=1,
    probe=3,
    product=4,
    install=0,
    rest=0,
    load=4,
    release=0,
    wait=1,
)
STEP = obj(
    op=choice(*OPS),
    hand=choice("left", "right"),
    target=dict(type="string"),
    args=dict(type="array", items=dict(type="number")),
)
SCHEMA = obj(
    why=dict(type="string"),
    decision=choice("replace", "continue", "stop", "finish"),
    steps=dict(type="array", items=STEP),
)
BRIEF = """你是 Astra，负责仿真装配多步规划、持续监督和改令。只输出结构化决策。根据现场和经验独立选择顺序，检查证据、净空、支撑。上一动作结束仅代表伺服达标。请用简短中文说明依据。静止待命时用 replace 一次给2到5个有关联的动作，允许单步；运行中安全则 continue 空数组，危险 stop，改令 replace 全面替换当前和后续动作。异常后保留既有成果，换方法，失持先张开并换视角重新定位再抓，不能直接搬。只有完整尝试并观察到目标后才 finish，失败要继续。
运行中收到的视图可能滞后，有动作时除明显异常尽量 continue。reacquire 记录失持对象、是否已打开和是否已换视角。目标为固定开门 N1。用铲刀刮取并移出打印件 link，第三指电机入座、连杆对齐、穿销，允许一次 install 程序装垫，实际弯曲、触压、回正。装掌 f1 f2 thumb 各两个孔独立放钉并电批紧固，撤双手保持，30g 试块用产品三指独立夹起保持并释放。无裁判反馈。attempts 是控制尝试，非通过。图纸单位 mm，掌面 palm 到三座偏移 [-28,36,0],[28,36,0],[0,-36,0]，每座两孔偏移 ±[19.5,14,0]，孔名 f1- f1+ f2- f2+ thumb- thumb+。销轴沿 X 在 f2 电机上方43。手腕 TCP 以世界绝对旋转向量rad 表示。铲柄 scraper 需多角度头部与右掌联合确认，负偏航朝右侧托盘，俯角约0.9，握姿见 scraper_rot。blade 作用点相对柄 [236,25,-67]。driver 端盖下方是握柄，批头在主轴下136。rack0 等为当前螺钉候选。颜色候选可能误判。
动作 hand=left/right，target 必填，非位移动作用 self。args 只能是数字数组。look [头偏航±0.52,俯角-0.35到1.56]。open []。move 或 carry 或 insert [dx,dy,dz,rx,ry,rz] 前三项是相对当前 points 内命名点的世界偏移，target=self 时相对执行时手腕，后三项是绝对腕旋转向量，三项都为9表示保持。move 空手，carry 须已夹持，insert 精细慢送。blade 同参数但控制铲刀工作点和刀姿。grip [屈曲-0.25到0.32] target 为可见对象名，须先移近，铲柄可试0.135。试提使用 carry 向上8至30毫米，检查后才能长运。motor 定位在外壳底面，左腕夹持参考为其上47毫米、沿X负向约14毫米。support [屈曲] 扶持。oppose [拇指对掌角±0.75]。drive [电批转速±12,持续ms] target 孔名，须有握批及另一手支撑。install [] 仅在完成持 pin 用 insert 试穿销后。bend [第二指屈曲]。probe [相对腕平移三项] 触测。product 或 load [产品f1,f2,thumb屈曲,对掌角]，load 持续至稳定。rest [] 撤手后等待保持。release [] 释放试块。wait [ms]。所有屈曲-0.25到0.32。尝试阶段以动作目标名区分，插销请夹 pin 后 insert，连杆和电机也须持件 insert，螺钉请 insert 到具名孔。没有目标就先换视角，near memory 只用于找回线索。"""


def prompt(packet):
    return (
        BRIEF
        + "\n"
        + Path("SKILL.md").read_text()
        + "\n现场\n"
        + json.dumps(packet, ensure_ascii=False, allow_nan=False)
    )


class Bus:
    def __init__(self, note, call=astra_cli.request):
        self.note, self.call = note, call
        self.live = {}
        self.results = queue.Queue()
        self.seq = self.epoch = self.last = 0
        self.snapshots = {}

    def invalidate(self):
        self.epoch += 1
        for _, cancel, _, _ in self.live.values():
            cancel.set()

    def send(self, t, packet, kind):
        self.seq += 1
        i, e = self.seq, self.epoch
        self.note("sample", id=i, epoch=e, kind=kind, packet=packet)
        if kind == "grid" and len(self.live) >= 2:
            self.note("unsent", id=i, reason="busy")
            return
        # Urgent observations bypass saturated periodic calls, never a FIFO.
        cancel = threading.Event()
        started = time.monotonic()

        def notify(event):
            self.note(event, id=i, from_sample_s=time.monotonic() - started)

        def run():
            try:
                result = self.call(prompt(packet), SCHEMA, notify, cancel)
                result.pop("input", None)
            except Exception as err:
                result = dict(output=None, error=repr(err))
            returned = time.monotonic()
            self.note("returned", id=i, latency_s=returned - started, **result)
            self.results.put((i, t, e, started, result.get("output")))

        th = threading.Thread(target=run)
        self.live[i] = (th, cancel, e, kind)
        self.snapshots[i] = packet
        th.start()

    def poll(self, now, wait=0):
        try:
            i, t, e, start, out = self.results.get(timeout=wait)
        except queue.Empty:
            return
        th, cancel, _, kind = self.live.pop(i)
        th.join()
        packet = self.snapshots.pop(i)
        age = time.monotonic() - start
        reason = (
            "superseded"
            if cancel.is_set() or e != self.epoch or i <= self.last
            else "stale"
            if now - t > 1200 or age > 45
            else "unavailable"
            if not out
            else ""
        )
        if reason:
            self.note("discard", id=i, reason=reason, age_ms=now - t)
            return
        self.last = i
        self.accepted = packet
        return i, out, kind

    def close(self, t):
        self.invalidate()
        while self.live:
            self.poll(t, 0.05)
