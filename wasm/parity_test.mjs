// Flies the same cases through the WASM build and the native build and compares them.
//   node wasm/parity_test.mjs SITE_DIR NATIVE_REFERENCE
//
// What has to match, and why:
//  - Parser counts, mode order and SAFE reasons must be identical. They come from integer
//    draws and byte handling, which do not depend on the platform.
//  - Transition times may differ by one 5 ms step. They compare floating-point estimates with
//    thresholds, and the two builds use different math libraries (log, sin, cos, pow) and may
//    fuse multiply-adds differently, so a borderline sample can fall either side.
//  - Error figures may differ by 0.001 m or m/s. Sensor values travel as float32, and near
//    101325 Pa one float32 step is 0.0078 Pa, or 0.65 mm of height. If a math library
//    rounds the other way, one reading can move by that much. The filter only weakens it.
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import path from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";
import test from "node:test";

const TIME_TOLERANCE_S = 0.005 + 1e-9;
const ERROR_TOLERANCE = 1e-3;
const COUNT_FIELDS = ["framesSent", "bytesSent", "packetsOk", "crcErrors", "badHeaders", "skippedBytes", "duplicates",
  "stale", "seqMissing", "seqRestarts", "invalidImu", "invalidBaro", "invalidGps", "errSamples"];
const NOMINAL = ["ARMED", "BOOST", "COAST", "DESCENT", "LANDED"];

const [siteDir, nativeBin] = process.argv.slice(2);
if (!siteDir || !nativeBin) {
  console.error("usage: node wasm/parity_test.mjs SITE_DIR NATIVE_REFERENCE");
  process.exit(2);
}
const params = path.join(path.dirname(fileURLToPath(import.meta.url)), "../params/tuned.txt");
const { createReceiver, CLEAN, HARSH, SENSOR, FAULT, TICKS_PER_SECOND } =
  await import(pathToFileURL(path.resolve(siteDir, "receiver.js")));
const rx = await createReceiver();

const seconds = (s) => Math.round(s * TICKS_PER_SECOND);
const order = (transitions) => transitions.map((t) => t.to);

function flyWasm({ seed, channel, fault }) {
  rx.reset(seed, channel);
  let faultStart = 0;
  if (fault) {
    rx.advance(seconds(fault.at));
    faultStart = rx.fault(fault.sensor, fault.kind, fault.seconds);
  }
  while (!rx.advance(1000).done);
  return { state: rx.state(), transitions: rx.transitions(), faultStart };
}

function flyNative(cases) {
  const lines = cases.map(({ seed, channel: c, fault }, i) =>
    [seed, c.loss, c.corrupt, c.truncate, c.duplicate, c.reorder, c.garbage,
      fault?.sensor ?? 0, fault?.kind ?? 0, wasm[i].faultStart, fault?.seconds ?? 0].join(" "));
  return execFileSync(nativeBin, [params], { input: lines.join("\n") + "\n", encoding: "utf8" })
    .trim().split("\n").map((l) => JSON.parse(l));
}

const cases = [];
for (let seed = 1; seed <= 20; seed++) cases.push({ name: `harsh link, seed ${seed}`, seed, channel: HARSH, nominal: true });
for (let seed = 1; seed <= 3; seed++) cases.push({ name: `clean link, seed ${seed}`, seed, channel: CLEAN, nominal: true });
cases.push(
  { name: "largest seed the page allows", seed: 4294967295, channel: HARSH, nominal: true },
  { name: "60% loss and 30% bit flips", seed: 5, channel: { ...HARSH, loss: 0.6, corrupt: 0.3 } },
  { name: "garbage before every frame", seed: 6, channel: { ...CLEAN, garbage: 1 } },
  { name: "IMU dropout in coast", seed: 1, channel: HARSH, fault: { at: 15, sensor: SENSOR.imu, kind: FAULT.dropout, seconds: 3 } },
  { name: "baro bad data in descent", seed: 2, channel: HARSH, fault: { at: 60, sensor: SENSOR.baro, kind: FAULT.badData, seconds: 3 } },
  { name: "GPS dropout for the whole flight", seed: 3, channel: HARSH, nominal: true, fault: { at: 0, sensor: SENSOR.gps, kind: FAULT.dropout, seconds: 1000 } },
);

const wasm = cases.map(flyWasm);
const native = flyNative(cases);
const worst = { time: 0, error: 0 };

cases.forEach((c, i) => {
  test(`matches native: ${c.name}`, () => {
    const { state, transitions } = wasm[i];
    const want = native[i];
    assert.deepEqual(transitions.map(({ from, to, reason }) => ({ from, to, reason })),
      want.transitions.map(({ from, to, reason }) => ({ from, to, reason })));
    if (c.nominal) assert.deepEqual(order(transitions), NOMINAL);
    transitions.forEach((t, k) => {
      const d = Math.abs(t.t - want.transitions[k].t);
      worst.time = Math.max(worst.time, d);
      assert.ok(d <= TIME_TOLERANCE_S, `${t.to}: wasm ${t.t}, native ${want.transitions[k].t}`);
    });
    assert.deepEqual(Object.fromEntries(COUNT_FIELDS.map((k) => [k, state[k]])), want.counts);
    for (const [k, v] of Object.entries(want.errors)) {
      const d = Math.abs(state[k] - v);
      worst.error = Math.max(worst.error, d);
      assert.ok(d <= ERROR_TOLERANCE, `${k}: wasm ${state[k]}, native ${v}`);
    }
  });
});

// The live controls have no native counterpart, so these check their stated behaviour.
test("setting the same link before the first tick changes nothing", () => {
  rx.reset(1, CLEAN);
  rx.setChannel(HARSH);
  while (!rx.advance(1000).done);
  assert.deepEqual(rx.state(), wasm[0].state);
});

test("losing the whole link in coast ends in SAFE on the IMU watchdog", () => {
  rx.reset(1, HARSH);
  rx.advance(seconds(15));
  rx.setChannel({ ...HARSH, loss: 1 });
  rx.advance(seconds(1));
  rx.setChannel(HARSH);
  while (!rx.advance(1000).done);
  const last = rx.transitions().at(-1);
  assert.deepEqual([last.to, last.reason], ["SAFE", "imu_timeout"]);
  assert.ok(last.t > 15.4 && last.t < 15.6, `at ${last.t}`);
});

test("a garbage burst is skipped and the flight stays nominal", () => {
  rx.reset(1, CLEAN);
  rx.advance(seconds(15));
  rx.burst(500);
  while (!rx.advance(1000).done);
  assert.deepEqual(order(rx.transitions()), NOMINAL);
  assert.ok(rx.state().skippedBytes >= 500);
});

test("only one sensor fault per flight, and abort reaches SAFE", () => {
  rx.reset(1, HARSH);
  rx.advance(seconds(10));
  assert.ok(rx.fault(SENSOR.gps, FAULT.dropout, 1) > 0);
  assert.equal(rx.fault(SENSOR.imu, FAULT.dropout, 1), -1);
  rx.abort();
  rx.advance(1);
  assert.deepEqual([rx.state().mode, rx.state().safeReason], ["SAFE", "abort"]);
});

test("byte marks label whole frames on a clean link", () => {
  rx.reset(1, CLEAN);
  rx.advance(seconds(5));
  const { bytes, marks } = rx.bytes();
  assert.equal(bytes.length, 192);
  // Bytes from before the first sync pair in the history can be unlabelled, but not in the visible part.
  assert.ok(marks.every((m) => m >= 1 && m <= 3), `marks ${[...new Set(marks)]}`);
});

test.after(() => {
  console.log(`cases compared: ${cases.length}`);
  console.log(`largest transition time difference: ${worst.time} s (allowed ${TIME_TOLERANCE_S})`);
  console.log(`largest error-figure difference: ${worst.error} m or m/s (allowed ${ERROR_TOLERANCE})`);
});
