import { build } from "esbuild";
import fs from "node:fs";
const js = async (file, define = {}) =>
  (
    await build({
      entryPoints: [file + ".js"],
      bundle: true,
      minify: true,
      write: false,
      define,
    })
  ).outputFiles[0].text;
const terms = [
  "Adapted from Rainbow Robotics rby1-sdk dc2b2c35cfc41f9dc0a2793540e94ec25566e8a1",
  "Modified for Studio: visual link selection, simplification, quantization, rig and materials.",
  fs.readFileSync("rby1/NOTICE", "utf8"),
  fs.readFileSync("rby1/LICENSE", "utf8"),
]
  .join("\n")
  .replaceAll("&", "&amp;")
  .replaceAll("<", "&lt;")
  .replaceAll(">", "&gt;");
const template = fs
  .readFileSync("index.html", "utf8")
  .replace("__ROBOT_TERMS__", () => terms);
const pkg = fs
  .readFileSync("../downloads/manufactory-training.zip")
  .toString("base64");
const code = await js("app", {
  TRAIN_ZIP: JSON.stringify(pkg),
  HTML_TEMPLATE: JSON.stringify(
    template.replace(
      "</html>",
      "<!--" +
        fs.readFileSync("node_modules/three/LICENSE", "utf8") +
        "--></html>",
    ),
  ),
  WORKER_CODE: JSON.stringify(await js("worker")),
});
fs.writeFileSync(
  "Studio.html",
  template.replace(
    "</html>",
    () =>
      "<script>" +
      code.replace(/[ \t]+$/gm, "").replaceAll("</script", "<\\/script") +
      "</script><!--" +
      fs.readFileSync("node_modules/three/LICENSE", "utf8") +
      "--></html>",
  ),
);
fs.copyFileSync("Studio.html", "../skills/manufactory-sim/scripts/Studio.html");
