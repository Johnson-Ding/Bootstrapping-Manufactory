import { trial, fit } from "./engine.js";
let c,
  w,
  i,
  paused = false,
  timer;
function next() {
  if (paused || i >= 48) return;
  const row = trial(c, w, i++);
  postMessage({ row, i });
  // Pace UI updates so pause and cancellation are usable for this small fixture.
  timer = setTimeout(next, 70);
}
onmessage = ({ data }) => {
  clearTimeout(timer);
  if (data.c) {
    c = data.c;
    w = fit(data.labels);
    i = data.i;
  }
  paused = data.pause;
  if (!paused) next();
};
