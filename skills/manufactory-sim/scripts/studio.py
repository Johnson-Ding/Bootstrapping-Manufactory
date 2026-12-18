"""Loopback-only Studio. No shell, file browser, arbitrary imports or robot commands."""
import argparse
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
        if self.path == "/api/status":
            return self.reply(dict(full=FULL, python=sys.version.split()[0]))
        self.reply({}, 404)

    def do_POST(self):
        if (self.headers.get("Host") != self.server.host or
            self.headers.get("Origin") != "http://" + self.server.host or
            self.headers.get("X-Studio") != "1"):
            return self.reply({}, 403)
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
    a = p.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", a.port), Handler) as server:
        server.folder = a.folder
        server.host = "127.0.0.1:" + str(server.server_port)
        url = "http://" + server.host + "/"
        print(url, flush=True)
        if not a.no_browser:
            webbrowser.open(url)
        server.serve_forever()


if __name__ == "__main__":
    main()
