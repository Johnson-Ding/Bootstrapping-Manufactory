"""Keep the product, core case and supervised run distinct across entry points."""
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]


class PublicDocsTest(unittest.TestCase):
    def test_product_and_case(self):
        for name in ("README.md", "README.zh-CN.md"):
            with self.subTest(name=name):
                text = (ROOT / name).read_text(encoding="utf-8")
                self.assertEqual(text.splitlines()[0], "# Real2Sim-Manufactory")
                self.assertRegex(text, r"\[[^\]]*自举manufactory[^\]]*\]\(examples/assembly02/README.md\)")
                self.assertIn("uv run --frozen python assembly02.py", text)
                self.assertIn("`assembly02_report`", text)
                self.assertIn("`assembly02`", text)

    def test_three_deliverables(self):
        for name in ("README.md", "README.zh-CN.md"):
            text = (ROOT / name).read_text(encoding="utf-8")
            _, intro, env, tools, case = text.split("\n## ")
            self.assertIn("downloads/manufactory-sim.zip", intro)
            self.assertIn(".claude/skills", env)
            self.assertIn("PASS", env)
            self.assertIn("FAIL", env)
            self.assertIn("incomplete", case)
            for term in ("MCP", "Skills", "自举manufactory", "Manufactory-Sim", "BH-03i"):
                self.assertIn(term, intro.split("![")[0])
            self.assertIn("line demo", env)
            for term in ("server.py", "SKILL.md", "embodied-harness.md", "System 2", "System 0"):
                self.assertIn(term, tools)
            for term in ("Manufactory-Sim", "BH-03i", "3/3", "0/23", "Maker", "assembly02"):
                self.assertIn(term, case)

    def test_download_and_copy(self):
        import html
        import re
        from zipfile import ZipFile

        page = (ROOT / "homepage/index.html").read_text(encoding="utf-8")
        self.assertIn('href="../downloads/manufactory-sim.zip" download=', page)
        self.assertLess(page.index('id="download"'), page.index('id="skills"'))
        self.assertLess(page.index('id="skills"'), page.index('id="case"'))
        box = page.split('id="instruction"', 1)[1].split("</div>", 1)[0]
        for locale, filename in [("zh-CN", "README.zh-CN.md"), ("en", "README.md")]:
            readme = (ROOT / filename).read_text(encoding="utf-8")
            command = readme.split("```text\n", 1)[1].split("\n```", 1)[0]
            self.assertEqual(command, re.search(f'<span lang="{locale}">([^<]+)', box)[1])
            manual = readme.split("```sh\n", 1)[1].split("\n```", 1)[0]
            self.assertIn(manual, html.unescape(page))
        with ZipFile(ROOT / "downloads/manufactory-sim.zip") as z:
            self.assertIsNone(z.testzip())
            self.assertEqual(len(set(z.namelist())), len(z.namelist()))
            for path in z.namelist():
                self.assertTrue(path.startswith("manufactory-sim/"))
                self.assertNotIn("..", Path(path).parts)
                self.assertEqual(z.read(path), (ROOT / "skills" / path).read_bytes())
            self.assertIn("manufactory-sim/SKILL.md", z.namelist())

    def test_offline_case(self):
        case = (ROOT / "examples/assembly02/README.md").read_text(encoding="utf-8")
        self.assertTrue(case.startswith("# 自举manufactory "))
        for phrase in ("supervised run `assembly02`", "cannot replay", "监督实验", "离线复核", "无法复演"):
            self.assertIn(phrase, case)

    def test_homepage(self):
        html = (ROOT / "homepage/index.html").read_text(encoding="utf-8")
        self.assertIn("<h2>自举manufactory</h2>", html)
        self.assertIn("python3 assembly02.py", html)
        self.assertIn("Manufactory-Sim", html)
        self.assertIn('href="#start"', html)
        self.assertIn("监督实验 assembly02", html)
        self.assertIn("supervised run assembly02", html)

    def test_illustration_scope_and_assets(self):
        from PIL import Image
        html = (ROOT / "homepage/index.html").read_text(encoding="utf-8")
        for phrase in ("工位仿真示意重建", "Illustrative workcell reconstruction",
                       "BLENDER CYCLES", "srcset=\"portrait.jpg\"", 'src="workcell.jpg"'):
            self.assertIn(phrase, html)
        for name in ("README.md", "README.zh-CN.md"):
            self.assertIn("](homepage/workcell.jpg)", (ROOT / name).read_text(encoding="utf-8"))
        for asset, size in (("workcell.jpg", (1728, 1080)), ("portrait.jpg", (1152, 1440))):
            with Image.open(ROOT / "homepage" / asset) as image:
                image.load()
                self.assertEqual(image.size, size)
                self.assertFalse(image.getexif())
                self.assertFalse({"icc_profile", "comment", "xmp"}.intersection(image.info))

    def test_public_case_aliases(self):
        import json
        data = json.loads((ROOT / "examples/assembly02/measurements.json").read_bytes())
        self.assertEqual(data["revision"], "inspection-v1")
        rows = json.loads((ROOT / "examples/equipment/results.json").read_bytes())
        self.assertEqual([r["revision"] for r in rows],
                         ["cell-v1", "hinged-v1", "open-v1", "open-v2", "open-v2"])
