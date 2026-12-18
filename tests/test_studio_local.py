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
                obj = {"schema":"lab.2", "frame":17}
                self.assertEqual(call("/api/save", "POST", obj, **h)[0], 200)
                self.assertEqual(call("/api/save", "POST", {}, **h)[0], 400)
                self.assertEqual(json.loads(call("/api/load", "POST", **h)[1]),obj)
            finally:
                app.shutdown()
