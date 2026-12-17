import { compare, fit } from "./engine.js";
onmessage = ({ data: { c, labels } }) => {
  const w = fit(labels);
  postMessage({ w, rows: compare(c, w) });
};
