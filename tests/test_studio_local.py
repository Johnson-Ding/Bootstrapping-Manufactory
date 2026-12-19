import http.client
import json
from pathlib import Path
import tempfile
import threading
import unittest
import runpy

server = runpy.run_path(str(Path(__file__).resolve().parents[1] / "skills/manufactory-sim/scripts/studio.py"))


class StudioTest(unittest.TestCase):
    def test_local(self):
        with tempfile.TemporaryDirectory() as tmp, server["ThreadingHTTPServer"](
            ("127.0.0.1", 0), server["Handler"]
        ) as app:
            app.folder = Path(tmp)
            app.host = f"127.0.0.1:{app.server_port}"
            threading.Thread(target=app.serve_forever, daemon=True).start()
            try:
                def call(path, method="GET", data=None, **headers):
                    con = http.client.HTTPConnection(app.host, timeout=3)
                    con.request(method, path, json.dumps(data), headers)
                    r = con.getresponse()
                    result = r.status, r.read()
                    con.close()
                    return result
                self.assertIn(b'studio-local', call("/")[1])
                self.assertEqual(call("/api/status", Host="other")[0], 403)
                self.assertEqual(call("/../README.md")[0], 404)
                self.assertEqual(call("/api/check", "POST")[0], 403)
                h = {"Origin":"http://" + app.host, "X-Studio":"1"}
                self.assertFalse(json.loads(call("/api/status")[1])["workcell"])
                self.assertEqual(call("/api/workcell", "POST", **h)[0], 404)
                app.workcell = app.folder / "test.rbcell"
                app.workcell.write_bytes(b"private")
                self.assertTrue(json.loads(call("/api/status")[1])["workcell"])
                self.assertEqual(call("/api/workcell")[0], 404)
                self.assertEqual(call("/api/workcell", "POST")[0], 403)
                self.assertEqual(call("/api/workcell", "POST", **h), (200, b"private"))
                self.assertEqual(call("/api/workcell?path=test", "POST", **h)[0], 404)
                obj = {"schema":"lab.2", "frame":17}
                self.assertEqual(call("/api/save", "POST", obj, **h)[0], 200)
                self.assertEqual(call("/api/save", "POST", {}, **h)[0], 400)
                self.assertEqual(json.loads(call("/api/load", "POST", **h)[1]),obj)
            finally:
                app.shutdown()

    def test_release_archives(self):
        from base64 import b64encode
        from hashlib import sha256
        from zipfile import ZipFile

        root = Path(__file__).resolve().parents[1]
        skill = root / "skills/manufactory-sim"
        html = (root / "studio/Studio.html").read_bytes()
        self.assertEqual(html, (skill / "scripts/Studio.html").read_bytes())
        self.assertNotIn(b"__ROBOT_TERMS__", html)
        for name in ("LICENSE", "NOTICE"):
            self.assertIn((root / "studio/rby1" / name).read_bytes(), html)
        robot = json.loads((root / "studio/rby1/robot.json").read_text())
        self.assertIn(robot["data"].encode(), html)
        self.assertEqual(len(robot["meshes"]), 72)
        packages = root / "downloads"
        lines = []
        for name in ("manufactory-sim", "manufactory-training"):
            path = packages / (name + ".zip")
            data = path.read_bytes()
            lines.append(f"{sha256(data).hexdigest()}  downloads/{path.name}")
            with ZipFile(path) as archive:
                self.assertIsNone(archive.testzip())
                if name == "manufactory-sim":
                    files = server["FILES"]
                else:
                    self.assertIn(b64encode(data), html)
                    files = ["LICENSE", "SKILL.md", "sample.json", "system0.md",
                             "scripts/cli.js", "scripts/engine.js", "scripts/harness.py",
                             "scripts/intake.py", "scripts/package.json", "scripts/requirements.txt"]
                self.assertEqual(archive.namelist(), sorted(f"{name}/{f}" for f in files))
        self.assertEqual((packages / "SHA256SUMS").read_text().splitlines(), lines)
