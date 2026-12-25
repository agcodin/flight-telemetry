// Thin wrapper over the C functions in wasm/binding.cpp. The page and the Node test share it.
import createModule from "./ft_receiver.js";

export const MODES = ["PREFLIGHT", "ARMED", "BOOST", "COAST", "DESCENT", "LANDED", "SAFE"];
export const SAFE_REASONS = ["none", "imu_timeout", "baro_timeout", "bad_data", "abort"];
export const SENSOR = { imu: 1, baro: 2, gps: 3 };
export const FAULT = { dropout: 0, badData: 1 };
export const TICKS_PER_SECOND = 200;

// Fraction of frames affected, in the order of ChannelConfig in include/ft/sim.hpp.
const CHANNEL_FIELDS = ["loss", "corrupt", "truncate", "duplicate", "reorder", "garbage"];
export const CLEAN = { loss: 0, corrupt: 0, truncate: 0, duplicate: 0, reorder: 0, garbage: 0 };
export const HARSH = { loss: 0.03, corrupt: 0.02, truncate: 0.01, duplicate: 0.02, reorder: 0.02, garbage: 0.005 };

const STATE_FIELDS = [
  "t", "tick", "mode", "safeReason", "calDone", "launchT", "burnoutT", "apogeeT", "apogeeH", "touchdownT",
  "framesSent", "bytesSent",
  "packetsOk", "crcErrors", "badHeaders", "skippedBytes", "duplicates", "stale", "seqMissing", "seqRestarts",
  "invalidImu", "invalidBaro", "invalidGps",
  "errSamples", "rmseAlt", "rmseVel", "maxAlt", "maxVel",
];
// Column numbers in the rows that advance() returns.
export const SAMPLE = { t: 0, trueH: 1, trueV: 2, h: 3, v: 4, sdH: 5, sdV: 6, estT: 7, estTrueH: 8, estTrueV: 9, mode: 10, size: 11 };
export const READING = { sensor: 0, t: 1, h: 2, v: 3, size: 4 };

const channelArgs = (c) => CHANNEL_FIELDS.map((k) => c[k]);

export async function createReceiver() {
  const m = await createModule();
  // The heap views are replaced when memory grows, so read them again on every call.
  const doubles = (ptr, n) => m.HEAPF64.slice(ptr / 8, ptr / 8 + n);

  return {
    reset(seed, channel) {
      if (!m._ft_reset(seed, ...channelArgs(channel))) throw new Error("params/tuned.txt did not parse");
    },
    setChannel(channel) { m._ft_set_channel(...channelArgs(channel)); },
    burst(bytes) { m._ft_burst(bytes); },
    fault(sensor, kind, seconds) { return m._ft_fault(sensor, kind, seconds); },
    abort() { m._ft_abort(); },
    // Runs up to `ticks` steps of 5 ms and returns what the plots need from them.
    advance(ticks) {
      const done = m._ft_advance(ticks) === 1;
      return {
        done,
        samples: doubles(m._ft_samples(), m._ft_sample_count() * SAMPLE.size),
        readings: doubles(m._ft_readings(), m._ft_reading_count() * READING.size),
      };
    },
    state() {
      const ptr = m._ft_state(); // also fills the buffer that ft_state_size() measures
      const values = doubles(ptr, m._ft_state_size());
      if (values.length !== STATE_FIELDS.length) throw new Error("receiver.js and binding.cpp disagree on ft_state");
      const s = Object.fromEntries(STATE_FIELDS.map((k, i) => [k, values[i]]));
      s.mode = MODES[s.mode];
      s.safeReason = SAFE_REASONS[s.safeReason];
      return s;
    },
    transitions() {
      const v = doubles(m._ft_transitions(), m._ft_transition_count() * 4);
      const out = [];
      for (let i = 0; i < v.length; i += 4)
        out.push({ t: v[i], from: MODES[v[i + 1]], to: MODES[v[i + 2]], reason: SAFE_REASONS[v[i + 3]] });
      return out;
    },
    // Newest received bytes. A mark is 0 for skipped, 1 to 3 for IMU, baro and GPS, 4 for a frame still arriving.
    bytes() {
      const ptr = m._ft_bytes();
      const marks = m._ft_byte_marks();
      const n = m._ft_byte_count();
      return { bytes: m.HEAPU8.slice(ptr, ptr + n), marks: m.HEAPU8.slice(marks, marks + n) };
    },
  };
}
