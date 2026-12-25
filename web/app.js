import { createReceiver, CLEAN, HARSH, SENSOR, FAULT, SAMPLE, READING, TICKS_PER_SECOND } from "./receiver.js";
import { Plot, Rows, niceStep } from "./plot.js";

const $ = (id) => document.getElementById(id);

const SLIDERS = [
  ["loss", "Frames lost"],
  ["corrupt", "Frames with 1 to 3 flipped bits"],
  ["garbage", "Frames preceded by garbage"],
  ["truncate", "Frames cut short"],
  ["duplicate", "Frames sent twice"],
  ["reorder", "Frames delivered late"],
];
const STATS = [
  ["framesSent", "Frames sent"],
  ["packetsOk", "Good packets delivered"],
  ["crcErrors", "CRC failures"],
  ["badHeaders", "Bad headers"],
  ["skippedBytes", "Bytes skipped to resync"],
  ["duplicates", "Duplicates dropped"],
  ["stale", "Late packets dropped"],
  ["seqMissing", "Sequence gaps unfilled"],
  ["seqRestarts", "Jumps taken as a sender restart"],
  ["invalid", "Values rejected by range checks"],
];
const MODE_TEXT = {
  PREFLIGHT: "The receiver is averaging sensor readings on the pad to calibrate the filter.",
  ARMED: "The receiver is armed and waiting for more than 2 g for 0.1 s.",
  BOOST: "The motor is burning. The receiver waits for the force to fall below 0.5 g.",
  COAST: "The motor has burned out and the vehicle is climbing. The receiver waits for the estimated velocity to reach zero.",
  DESCENT: "The vehicle is coming down. LANDED needs a height below 10 m and a speed below 2 m/s for 2 s.",
  LANDED: "The receiver has decided that the vehicle is on the ground.",
};
const SAFE_TEXT = {
  imu_timeout: "No valid IMU packet arrived for more than 0.5 s, so the receiver went to SAFE.",
  baro_timeout: "No valid barometer packet arrived for more than 1 s, so the receiver went to SAFE.",
  bad_data: "Three invalid IMU or barometer samples arrived in a row, so the receiver went to SAFE.",
  abort: "The receiver went to SAFE because you sent the abort command.",
};
const TRUTH_EVENT = { BOOST: ["launch", "launchT"], COAST: ["burnout", "burnoutT"], DESCENT: ["apogee", "apogeeT"], LANDED: ["touchdown", "touchdownT"] };
const NOMINAL = "ARMED BOOST COAST DESCENT LANDED";
const SHORT_MODE = { PREFLIGHT: "PRE", ARMED: "ARM", BOOST: "BST", COAST: "CST", DESCENT: "DES", LANDED: "LND", SAFE: "SAFE" };
const HELD_AFTER_S = 0.25;   // older than this, the estimate is shown as held

// Columns of the plotted rows. x is the estimate's own time stamp, or the present once it is held.
const C = { t: 0, trueH: 1, trueV: 2, x: 3, h: 4, v: 5, errH: 6, errV: 7, bandH: 8, bandV: 9, held: 10, size: 11 };
const R = { t: 0, h: 1, v: 2, errH: 3, errV: 4, size: 5 };

const plots = { mode: new Plot($("p-mode")), alt: new Plot($("p-alt")), vel: new Plot($("p-vel")),
  errAlt: new Plot($("p-erralt")), errVel: new Plot($("p-errvel")) };

let rx, theme, flight;
let link = { ...HARSH };
let playing = false, lastFrame = null, owed = 0, dirty = true, cursor = null, lastBytes = 0;

// ---- flight state -------------------------------------------------------------------------

function newFlight() {
  const seed = Math.min(4294967295, Math.max(0, Math.floor(Number($("seed").value) || 0)));
  $("seed").value = seed;
  rx.reset(seed, link);
  flight = { samples: new Rows(C.size), baro: new Rows(R.size), gps: new Rows(R.size), actions: [], done: false,
    state: rx.state(), transitions: [], logged: "" };
  owed = 0;
  cursor = null;
  $("fault").disabled = false;
  $("abort").disabled = false;
  $("fault-note").textContent = "The simulator supports one sensor fault per flight.";
  drawBytes();
  dirty = true;
}

function ingest({ samples, readings }) {
  const f = flight;
  for (let i = 0; i < samples.length; i += SAMPLE.size) {
    const s = (k) => samples[i + SAMPLE[k]];
    const started = s("estT") >= 0;
    const held = started && s("t") - s("estT") > HELD_AFTER_S;
    const est = (k) => (started ? s(k) : NaN);
    f.samples.push([s("t"), s("trueH"), s("trueV"), started && !held ? s("estT") : s("t"), est("h"), est("v"),
      est("h") - s(held ? "trueH" : "estTrueH"), est("v") - s(held ? "trueV" : "estTrueV"),
      2 * est("sdH"), 2 * est("sdV"), held ? 1 : 0]);
  }
  for (let i = 0; i < readings.length; i += READING.size) {
    const t = readings[i + READING.t], h = readings[i + READING.h], v = readings[i + READING.v];
    const isGps = readings[i + READING.sensor] === SENSOR.gps;
    const row = f.samples.search(C.t, t - 1e-6);
    if (!Number.isFinite(h) || row >= f.samples.length) continue;
    (isGps ? f.gps : f.baro).push([t, h, v, h - f.samples.at(row, C.trueH), v - f.samples.at(row, C.trueV)]);
  }
}

function advance(ticks) {
  const result = rx.advance(ticks);
  ingest(result);
  flight.state = rx.state();
  flight.transitions = rx.transitions();
  if (result.done) { flight.done = true; setPlaying(false); }
  dirty = true;
}

function act(text) {
  flight.actions.push({ t: flight.state.t, text });
  dirty = true;
}

function setPlaying(on) {
  if (on && flight.done) newFlight();
  playing = on;
  lastFrame = null;
  $("play").textContent = on ? "Pause" : "Play";
  dirty = true;
}

// ---- drawing ------------------------------------------------------------------------------

function readTheme() {
  const css = getComputedStyle(document.documentElement);
  theme = Object.fromEntries(["ink", "muted", "grid", "truth", "est", "band", "baro", "gps", "bad", "bad-bg", "mode-bg"]
    .map((k) => [k, css.getPropertyValue("--" + k).trim()]));
  dirty = true;
}

function timeRange() {
  const t = flight.state.t;
  switch ($("view").value) {
    case "last": return [Math.max(0, t - 20), Math.max(20, t)];
    case "first": return [0, 30];
    default: return [0, [30, 60, 100, 150].find((v) => t <= v) ?? Math.max(195, t)];
  }
}

function extent(rows, from, to, columns, start) {
  let [lo, hi] = start;
  for (let i = from; i < to; i++)
    for (const c of columns) { const v = rows.at(i, c); if (v < lo) lo = v; if (v > hi) hi = v; }
  return [lo, hi];
}

function drawSeries(plot, range, xRange, q) {
  const s = flight.samples;
  const from = Math.max(0, s.search(C.t, xRange[0]) - 1);
  const to = Math.min(s.length, s.search(C.t, xRange[1]) + 1);
  plot.begin(theme, xRange, range(s, from, to));
  const middle = q.error ? (i) => (Number.isNaN(s.at(i, q.est)) ? NaN : 0) : (i) => s.at(i, q.est);
  plot.band(s, from, to, C.t, middle, (i) => s.at(i, q.band), theme.band);
  if (q.truth) plot.line(s, from, to, C.t, (i) => s.at(i, q.truth), { color: theme.truth, width: 5 });
  const mark = (rows, shape, color) => plot.markers(rows, rows.search(R.t, xRange[0]), rows.search(R.t, xRange[1]), R.t,
    (i) => rows.at(i, q.reading), shape, color);
  if (q.baro) mark(flight.baro, "square", theme.baro);
  mark(flight.gps, "cross", theme.gps);
  plot.line(s, from, to, C.x, (i) => (s.at(i, C.held) ? NaN : s.at(i, q.est)), { color: theme.est, width: 1.75 });
  plot.line(s, from, to, C.x, (i) => (s.at(i, C.held) ? s.at(i, q.est) : NaN), { color: theme.est, width: 1.75, dash: [5, 4] });
  if (cursor !== null) plot.cursor(cursor);
  plot.end();
}

// A dip below zero that is too small to see does not earn a negative axis.
const valueRange = (columns, start) => (s, from, to) => {
  const [lo, hi] = extent(s, from, to, columns, start);
  return [lo > -0.03 * hi ? 0 : lo, hi];
};
// Symmetric about zero, and never tighter than `least`, so a small error looks small.
const errorRange = (columns, least) => (s, from, to) => {
  const [lo, hi] = extent(s, from, to, columns, [-least, least]);
  const m = Math.max(-lo, hi);
  const step = niceStep(m, 2);
  const limit = Math.ceil(m / step - 1e-9) * step;
  return [-limit, limit];
};

function drawModes(xRange) {
  const p = plots.mode, { ctx } = p, now = flight.state.t;
  p.begin(theme, xRange, null);
  const spans = [{ t: 0, to: "PREFLIGHT" }, ...flight.transitions];
  const height = p.bottom - p.top;
  ctx.textAlign = "left";
  ctx.textBaseline = "middle";
  spans.forEach(({ t, to }, i) => {
    const a = Math.max(p.left, p.X(t)), b = Math.min(p.right, p.X(spans[i + 1]?.t ?? now));
    if (b <= a) return;
    const safe = to === "SAFE";
    ctx.fillStyle = safe ? theme["bad-bg"] : theme["mode-bg"];
    ctx.fillRect(a, p.top, b - a, height);
    ctx.fillStyle = safe ? theme.bad : theme.muted;
    ctx.fillRect(a, p.top, 1.5, height);
    ctx.font = "600 11px system-ui, sans-serif";
    // Drop to a shorter name when the span is narrow. The flight log has them all in full.
    const label = [to, SHORT_MODE[to], to[0]].find((l) => ctx.measureText(l).width + 8 < b - a);
    if (label) { ctx.fillStyle = safe ? theme.bad : theme.ink; ctx.fillText(label, a + 5, p.top + height / 2); }
  });
  ctx.fillStyle = theme.baro;
  for (const { t } of flight.actions) {
    const x = p.X(t);
    ctx.beginPath();
    ctx.moveTo(x - 4, p.bottom + 1);
    ctx.lineTo(x + 4, p.bottom + 1);
    ctx.lineTo(x, p.bottom - 7);
    ctx.fill();
  }
  if (cursor !== null) p.cursor(cursor);
  p.end();
}

const fixed = (v, digits) => (Number.isFinite(v) ? v.toFixed(digits).replace("-", "\u2212") : "none yet");

function drawValues() {
  const s = flight.samples;
  if (!s.length) {
    for (const cell of document.querySelectorAll(".values td")) cell.textContent = "none yet";
    $("values-at").textContent = "Values now";
    return;
  }
  const row = cursor === null ? s.length - 1 : Math.min(s.length - 1, s.search(C.t, cursor));
  const v = (c) => s.at(row, c);
  $("values-at").textContent = `${cursor === null ? "Values now" : "Values at the cursor"}, t = ${v(C.t).toFixed(2)} s${v(C.held) ? " (estimate held, no new data)" : ""}`;
  // While data flows, truth is taken at the estimate's own time stamp, as the C++ scoring does.
  for (const [id, est, err, band, truth, digits] of [["h", C.h, C.errH, C.bandH, C.trueH, 2], ["v", C.v, C.errV, C.bandV, C.trueV, 3]]) {
    $("v-" + id).textContent = fixed(v(est), digits);
    $("v-sd" + id).textContent = Number.isFinite(v(band)) ? "\u00b1" + v(band).toFixed(digits) : "none yet";
    $("v-t" + id).textContent = fixed(Number.isFinite(v(est)) ? v(est) - v(err) : v(truth), digits);
    $("v-e" + id).textContent = fixed(v(err), digits);
  }
  const strip = $("p-mode");
  strip.setAttribute("aria-valuemax", flight.state.t.toFixed(1));
  strip.setAttribute("aria-valuenow", v(C.t).toFixed(1));
  strip.setAttribute("aria-valuetext", `${v(C.t).toFixed(1)} seconds, altitude estimate ${fixed(v(C.h), 1)} metres, error ${fixed(v(C.errH), 2)}`);
}

function drawStats() {
  const s = flight.state;
  for (const [key] of STATS) {
    const value = key === "invalid" ? s.invalidImu + s.invalidBaro + s.invalidGps : s[key];
    let text = value.toLocaleString("en-US");
    if (key === "packetsOk" && s.framesSent) text += ` (${(100 * value / s.framesSent).toFixed(1)}%)`;
    $("s-" + key).textContent = text;
  }
}

function drawBytes() {
  const { bytes, marks } = rx.bytes();
  let html = "", sync = 0, left = 0;   // bytes left of the current sync pair, and of the current valid frame
  for (let i = 0; i < bytes.length; i++) {
    const hex = bytes[i].toString(16).padStart(2, "0").toUpperCase();
    const mark = marks[i];
    if (mark === 0 || mark === 4) {
      left = 0;
      html += mark === 0 ? `<s class="bad">${hex}</s> ` : `<span class="pending">${hex}</span> `;
      continue;
    }
    if (left === 0 && bytes[i] === 0xa5 && bytes[i + 1] === 0x5a) { left = [0, 36, 20, 30][mark]; sync = 2; }
    if (left > 0) left--;
    html += sync > 0 ? `<b class="sync">${hex}</b> ` : hex + " ";
    if (sync > 0) sync--;
  }
  $("bytes").innerHTML = html || "Nothing has been received yet.";
}

function drawLog() {
  const { transitions, actions, state } = flight;
  const rows = transitions.map(({ t, to, reason }) => {
    let detail = to === "SAFE" ? `Reason ${reason}` : "";
    if (TRUTH_EVENT[to]) {
      const [event, field] = TRUTH_EVENT[to];
      const late = t - state[field];
      detail = state[field] < 0 || late < 0 ? `Too early, before the true ${event}` : `${late.toFixed(3)} s after the true ${event}`;
    }
    return { t, name: `Mode ${to}`, detail, safe: to === "SAFE" };
  });
  for (const a of actions) rows.push({ t: a.t, name: "Your change", detail: a.text });
  rows.sort((a, b) => a.t - b.t);
  const key = JSON.stringify(rows);
  if (key === flight.logged) return;
  flight.logged = key;
  $("log").replaceChildren(...rows.map((r) => {
    const tr = document.createElement("tr");
    for (const text of [r.t.toFixed(3) + " s", r.name, r.detail]) tr.insertCell().textContent = text;
    if (r.safe) tr.cells[1].className = "bad";
    return tr;
  }));
}

function statusText() {
  const { state: s, transitions, done } = flight;
  const parts = [];
  if (done) {
    if (transitions.map((x) => x.to).join(" ") === NOMINAL) parts.push("The flight is over and the receiver went through every mode in the right order.");
    else if (s.mode === "SAFE") parts.push(`The flight is over and the receiver ended in SAFE. ${SAFE_TEXT[s.safeReason]}`);
    else parts.push(`The flight is over but the receiver still says ${s.mode}, which is wrong.`);
    if (s.errSamples) parts.push(`The altitude error was ${s.rmseAlt.toFixed(2)} m RMS and ${s.maxAlt.toFixed(2)} m at worst, counted whenever a new packet updated the estimate before touchdown.`);
    return parts.join(" ");
  }
  if (s.t === 0) return "Ready to fly. Press Play, then raise the damage and watch the receiver.";
  if (s.mode === "SAFE") parts.push(SAFE_TEXT[s.safeReason], "SAFE is latched, so it stays there while the simulated vehicle keeps flying.");
  else parts.push(MODE_TEXT[s.mode]);
  const { samples } = flight, last = samples.length - 1;
  if (last < 0) return parts.join(" ");
  if (samples.at(last, C.held)) parts.push("No usable packets are arriving, so the estimate is frozen and its 2 sigma band does not grow.");
  else if (Math.abs(samples.at(last, C.errH)) > 3 * samples.at(last, C.bandH)) parts.push("The altitude error is far outside the filter's own 2 sigma band, so the filter is wrong without knowing it.");
  return parts.join(" ");
}

function render() {
  const xRange = timeRange();
  drawModes(xRange);
  drawSeries(plots.alt, valueRange([C.trueH, C.h], [0, 20]), xRange, { est: C.h, truth: C.trueH, band: C.bandH, reading: R.h, baro: true });
  drawSeries(plots.vel, valueRange([C.trueV, C.v], [-5, 5]), xRange, { est: C.v, truth: C.trueV, band: C.bandV, reading: R.v });
  drawSeries(plots.errAlt, errorRange([C.errH, C.bandH], 5), xRange, { est: C.errH, error: true, band: C.bandH, reading: R.errH, baro: true });
  drawSeries(plots.errVel, errorRange([C.errV, C.bandV], 1), xRange, { est: C.errV, error: true, band: C.bandV, reading: R.errV });
  drawValues();
  drawStats();
  drawLog();
  $("clock").textContent = `t = ${flight.state.t.toFixed(1)} s`;
  const mode = $("mode");
  mode.textContent = flight.state.mode;
  mode.classList.toggle("safe", flight.state.mode === "SAFE");
  const status = statusText();
  if ($("status").textContent !== status) $("status").textContent = status;
}

function frame(now) {
  requestAnimationFrame(frame);
  if (playing) {
    // A slow frame or a hidden tab slows the flight down instead of making it jump.
    const elapsed = lastFrame === null ? 0 : Math.min(now - lastFrame, 100) / 1000;
    lastFrame = now;
    owed += elapsed * Number($("speed").value) * TICKS_PER_SECOND;
    const ticks = Math.floor(owed);
    owed -= ticks;
    if (ticks > 0) advance(ticks);
    if (now - lastBytes > 150 || flight.done) { lastBytes = now; drawBytes(); }
  }
  if (dirty) { dirty = false; render(); }
}

// ---- controls -----------------------------------------------------------------------------

const percent = (v) => `${+(v * 100).toFixed(1)}%`;

function showLink() {
  for (const [key] of SLIDERS) {
    $("d-" + key).value = link[key] * 100;
    $("o-" + key).textContent = percent(link[key]);
  }
}

function setLink(next) {
  link = { ...next };
  rx.setChannel(link);
  showLink();
}

function buildControls() {
  for (const [key, label] of SLIDERS) {
    const row = document.createElement("div");
    row.className = "slider";
    row.innerHTML = `<label for="d-${key}">${label}</label><output id="o-${key}" for="d-${key}"></output><input id="d-${key}" type="range" min="0" max="100" step="0.5">`;
    $("sliders").append(row);
    const input = row.querySelector("input");
    input.addEventListener("input", () => setLink({ ...link, [key]: input.value / 100 }));
    input.addEventListener("change", () => act(`${label}, ${percent(link[key])}`));
  }
  for (const [key, label] of STATS) {
    const dt = document.createElement("dt"), dd = document.createElement("dd");
    dt.textContent = label;
    dd.id = "s-" + key;
    $("stats").append(dt, dd);
  }
  const presets = { clean: [CLEAN, "Clean link"], harsh: [HARSH, "Harsh link"], cut: [{ ...CLEAN, loss: 1 }, "Link cut, every frame lost"] };
  for (const button of document.querySelectorAll("[data-preset]")) {
    const [channel, label] = presets[button.dataset.preset];
    button.addEventListener("click", () => { setLink(channel); act(label); });
  }

  $("play").addEventListener("click", () => setPlaying(!playing));
  $("restart").addEventListener("click", () => { newFlight(); setPlaying(true); });
  $("seed").addEventListener("change", newFlight);
  $("view").addEventListener("change", () => { dirty = true; });
  $("burst").addEventListener("click", () => { rx.burst(500); act("500 garbage bytes"); });
  $("abort").addEventListener("click", () => {
    rx.abort();
    $("abort").disabled = true;
    act("Abort command");
  });
  $("fault").addEventListener("click", () => {
    const pick = (id) => $(id).selectedOptions[0].textContent;
    rx.fault(SENSOR[$("f-sensor").value], FAULT[$("f-kind").value], Number($("f-time").value));
    $("fault").disabled = true;
    $("fault-note").textContent = "This flight has used its one sensor fault. Restart to try another.";
    act(`${pick("f-sensor")} ${pick("f-kind")} ${pick("f-time")}`);
  });

  const setCursor = (t) => {
    cursor = t === null || !flight.samples.length ? null : Math.min(Math.max(t, 0), flight.state.t);
    dirty = true;
  };
  for (const plot of Object.values(plots)) {
    for (const type of ["pointermove", "pointerdown"]) plot.canvas.addEventListener(type, (e) => setCursor(plot.timeAt(e.clientX)));
    plot.canvas.addEventListener("pointerleave", (e) => { if (e.pointerType === "mouse") setCursor(null); });
  }
  $("p-mode").addEventListener("keydown", (e) => {
    const now = flight.state.t, at = cursor ?? now;
    const next = { ArrowLeft: at - 0.1, ArrowDown: at - 0.1, ArrowRight: at + 0.1, ArrowUp: at + 0.1,
      PageDown: at - 5, PageUp: at + 5, Home: 0, End: now, Escape: null }[e.key];
    if (next === undefined) return;
    e.preventDefault();
    setCursor(next);
  });
  $("p-mode").addEventListener("blur", () => setCursor(null));
}

// ---- start --------------------------------------------------------------------------------

try {
  rx = await createReceiver();
  buildControls();
  showLink();
  readTheme();
  matchMedia("(prefers-color-scheme: dark)").addEventListener("change", readTheme);
  new ResizeObserver(() => { dirty = true; }).observe(document.querySelector(".plots"));
  newFlight();
  $("play").disabled = $("restart").disabled = false;
  if (!matchMedia("(prefers-reduced-motion: reduce)").matches) setPlaying(true);
  requestAnimationFrame(frame);
} catch (error) {
  $("status").textContent = "The receiver could not start in this browser. The page needs WebAssembly and JavaScript modules.";
  $("mode").textContent = "ERROR";
  throw error;
}
