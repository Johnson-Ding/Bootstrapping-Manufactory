"""Loopback-only Studio. No shell, file browser, arbitrary imports or robot commands."""
import argparse
import io
import zipfile
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
FULL = (ROOT / "studio/verify_grip.py").is_file() and (ROOT / "research/n1_public/grip.py").is_file()
HTML = ROOT / "studio/Studio.html" if FULL else HERE / "Studio.html"
LOCK = threading.Lock()


# Keep downloads limited to the distribution manifest even in an installed skill.
FILES = """LICENSE
SKILL.md
agents/openai.yaml
assets/review.html
examples/assembly02/expected.json
examples/assembly02/measurements.json
examples/line/axis.json
examples/line/gauge.json
examples/line/layout.json
examples/line/miss.json
examples/line/none.json
examples/line/pass.json
examples/workcell/brief.md
examples/workcell/scene.xml
examples/workcell/spec.json
references/authoring.md
references/case-format.md
references/discovery.md
references/embodied-harness.md
references/episodes.md
references/experiments.md
references/indexing.md
references/inspection.md
references/multi-sku.json
references/robot-fit.md
references/system0.md
scripts/Studio.html
scripts/demo.py
scripts/discovery.py
scripts/episode.py
scripts/grasp.py
scripts/harness.py
scripts/illustrate.py
scripts/inspection.py
scripts/intake.py
scripts/judge.py
scripts/line.py
scripts/line_model.py
scripts/physics.py
scripts/preview_still.py
scripts/requirements.txt
scripts/robot_fit.py
scripts/sim.py
scripts/studio.py""".splitlines()


def bundle():
    if FULL:
        return (ROOT / "downloads/manufactory-sim.zip").read_bytes()
    out = io.BytesIO()
    base = HERE.parent
    with zipfile.ZipFile(out, "w") as z:
        for name in FILES:
            path = base / name
            if path.resolve() != path:
                raise ValueError("Unexpected link")
            z.writestr(zipfile.ZipInfo("manufactory-sim/" + name),
                       path.read_bytes(), compress_type=zipfile.ZIP_DEFLATED)
    return out.getvalue()


def check():
    if FULL:
        commands = [[sys.executable, "-m", "studio.verify_grip"]]
    else:
        commands = [[sys.executable, str(HERE / "demo.py"), op, "sample.json"]
                    for op in ("generate", "score")]
    with tempfile.TemporaryDirectory() as tmp:
        for cmd in commands:
            result = subprocess.run(cmd, cwd=ROOT if FULL else tmp, capture_output=True,
                                    check=True, timeout=120, text=True)
        return json.loads(result.stdout)


class Handler(BaseHTTPRequestHandler):
    def reply(self, data, status=200):
        html = isinstance(data, bytes)
        body = data if html else json.dumps(data,allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "text/html; charset=utf-8" if html else "application/json")
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; worker-src blob:; connect-src 'self'; img-src data: blob:; frame-ancestors 'none'")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.headers.get("Host") != self.server.host:
            return self.reply({}, 403)
        if self.path == "/":
            return self.reply(HTML.read_bytes().replace(b"<head>", b'<head><meta name="studio-local" content="1">', 1))
        if self.path == "/manufactory-sim.zip":
            try:
                data = bundle()
            except (OSError, ValueError):
                return self.reply({}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "application/zip")
            self.send_header("Content-Disposition", 'attachment; filename="manufactory-sim.zip"')
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            return self.wfile.write(data)
        if self.path == "/api/status":
            return self.reply(dict(full=FULL, python=sys.version.split()[0],
                                   workcell=bool(getattr(self.server, "workcell", None))))
        self.reply({}, 404)

    def do_POST(self):
        if (self.headers.get("Host") != self.server.host or
            self.headers.get("Origin") != "http://" + self.server.host or
            self.headers.get("X-Studio") != "1"):
            return self.reply({}, 403)
        if self.path == "/api/workcell":
            path = getattr(self.server, "workcell", None)
            if not path:
                return self.reply({}, 404)
            try:
                data = path.read_bytes()
            except OSError:
                return self.reply({}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Encoding", "gzip")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Cross-Origin-Resource-Policy", "same-origin")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            return self.wfile.write(data)
        if self.path == "/api/check":
            if not LOCK.acquire(False):
                return self.reply({}, 409)
            try:
                return self.reply(check())
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                print(type(exc).__name__, getattr(exc, "stderr", ""), file=sys.stderr)
                return self.reply({}, 500)
            finally:
                LOCK.release()
        if self.path not in ("/api/save", "/api/load"):
            return self.reply({}, 404)
        path = self.server.folder / "latest.json"
        try:
            if self.path == "/api/load":
                return self.reply(json.loads(path.read_bytes()) if path.exists() else None)
            size = int(self.headers.get("Content-Length", 0))
            if not 0 < size <= 2000000:
                return self.reply({}, 413)
            obj = json.loads(self.rfile.read(size))
            if not isinstance(obj, dict) or obj.get("schema") != "lab.2":
                return self.reply({}, 400)
            path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
            raw = json.dumps(obj, allow_nan=False)
            with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as f:
                f.write(raw)
            os.replace(f.name, path)
            self.reply({"saved": True})
        except (OSError, ValueError, RecursionError):
            self.reply({}, 400)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--no-browser", action="store_true")
    p.add_argument("--folder", type=Path, default=Path.home()/".manufactory"/"studio")
    p.add_argument("--workcell", type=Path, help="External RB-Y1 display pack (.rbcell)")
    a = p.parse_args()
    if a.workcell and (a.workcell.suffix != ".rbcell" or not a.workcell.is_file()):
        p.error("Expected an existing .rbcell file")
    with ThreadingHTTPServer(("127.0.0.1", a.port), Handler) as server:
        server.folder = a.folder
        server.workcell = a.workcell
        server.host = "127.0.0.1:" + str(server.server_port)
        url = "http://" + server.host + "/"
        print(url, flush=True)
        if not a.no_browser:
            webbrowser.open(url)
        server.serve_forever()


if __name__ == "__main__":
    main()
