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
const pkg = fs
  .readFileSync("../downloads/manufactory-training.zip")
  .toString("base64");
const code = await js("app", {
  TRAIN_ZIP: JSON.stringify(pkg),
  HTML_TEMPLATE: JSON.stringify(
    fs
      .readFileSync("index.html", "utf8")
      .replace(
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
  fs
    .readFileSync("index.html", "utf8")
    .replace(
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
