# Case format

A case is a private workspace. It can be moved with its assets. Start with `init` or run `example NEW_DIR` to inspect the bundled fixture.

| File | Purpose |
| --- | --- |
| `brief.md` | User intent and any corrections, retained verbatim when practical |
| `sources.json` | Original basenames, SHA-256 fingerprints, frame identifiers and requested sample times |
| `media/`, `sheet-*.jpg` | Local reference frames and labeled contact sheets. The original video stays in place. |
| `scene.xml`, `assets/` | Standard, editable MuJoCo model and resources |
| `spec.json` | Review labels, evidence, assumptions, decisions to make and optional evaluation |
| `reviews/<id>/` | Snapshot, PNGs, audit, checksums and self-contained HTML. Open the HTML directly. |
| `decisions.jsonl`, `runs/` | Local decision log and separate time-stamped trials |

Use MP4, MOV, M4V, MKV, WebM or AVI videos, and still images supported by Pillow, typically JPEG, PNG and WebP. Export key frames of an animated image as stills. Sampling uses the middle of each time bin plus any extra seconds. Use the requested seek times only as reference labels. Measure physical events independently. If a brief includes diagrams or PDF pages, inspect the originals and supply relevant local images alongside the text. When assets change, re-ingest into a fresh case if needed. Replacing an original video outside the case does not refresh its indexed frames.

## MJCF

Author a single self-contained XML tree. Expand includes and resolve imported models before review. Keep mesh and texture references relative, e.g. `file="assets/jaw.stl"`. Use only trusted, inspected assets. Preserve explicit mesh names when renaming files. Do not use plugins, absolute paths, directory overrides or symlinks. For CAD in millimeters, verify the bounding box and apply the conversion once. Do not infer exact metric depth from a single monocular shot without a scale reference.

Model world Z up in meters. Document axes. Use `<compiler angle="radian"/>` or explicitly declare degrees for XML rotations. Runtime hinge positions are radians. Box sizes are half-extents. Use named bodies, including bodies with no joints for fixed objects. For a loose part use a free joint and positive mass. For a door locate the hinge on the frame. Keep actuator limits explicit. If the intended starting pose requires nonzero joint positions or controls, provide a keyframe named `home` with the initial controls. The tools reset to it when available.

Give each camera a unique name. Local camera −Z looks forward, +Y is up. The preview renders at 1120 × 700, showing geom groups 0–2 and 4, hiding sites and other groups. Reserve group 3 for collision-only proxies. For a robot wrist camera include its physical offset from the link. Avoid fixed world cameras labeled as onboard.

## Review manifest

Use the user's language for labels. The following is a minimal example for a single object with a reference. IDs must match the actual case.

```json
{
  "title": "工位 A",
  "goal": "确认工件能否从料盘送到夹具。",
  "objects": [
    {"body":"tray","label":"左侧料盘","refs":["S01-02","brief","estimate"],
     "fixed":true,"note":"位置来自视频，宽度按 220 mm 估算。"}
  ],
  "views": [
    {"camera":"room","label":"工作区"},
    {"camera":"close","label":"夹具特写"}
  ],
  "assumptions":["桌面高度按 750 mm 估算。"],
  "questions":["料盘是否固定在桌上？"],
  "acceptance":["松指后工件在夹具内稳定 2 秒。"]
}
```

Each `body` and `camera` must exist. `refs` can include frame IDs, `brief` and `estimate`. When media exists, cite inspected frames. Use the `note` to distinguish measured, specified and inferred values. `fixed` optionally asserts a rigid connection to world, accounting for moving parents. For conditional clamps, describe their real state rather than asserting a permanent weld.

The preflight runs 0.35 s at the initial controls. Starting drift over 10 mm, penetration over 2 mm, a failed fixed/movable assertion or solver warning blocks trial approval. These are coarse screening thresholds for stationary workcells. They do not establish dimensional tolerances. For a moving process, provide its stationary ready state and start motion in the controller. Verify camera placement, contact masks and controller limits separately.

`view CASE` opens MuJoCo for local exploration. On macOS use the environment's `mjpython` for the viewer if needed. The HTML displays captured views. Decisions downloaded by the page must be returned to the agent or imported locally. The local history guards workflow ordering and does not authenticate the reviewer. A changed input gets a different review ID. Never run an external controller against a different model than the one reviewed.
