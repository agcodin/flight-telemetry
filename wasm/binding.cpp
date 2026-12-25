// C interface that lets JavaScript step the simulator and receiver one tick at a time.
//
// Everything that matters runs in ft_core, unmodified. This file only repeats the loop
// in run_flight() (src/flight.cpp), split so the caller can stop between ticks, change
// the link and read the state. wasm/parity_test.mjs checks that the two loops agree.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "ft/flight.hpp"
#include "tuned_params.hpp"

using namespace ft;

namespace {

constexpr int kSampleEvery = 4;             // one plot sample every 20 ms
constexpr std::size_t kByteHistory = 512;   // received bytes kept for the raw view
constexpr std::size_t kByteView = 192;      // how many of those the caller sees
constexpr std::size_t kSampleFields = 11;
constexpr std::size_t kReadingFields = 4;

// A byte of a valid frame is marked with its PacketType (1 to 3).
constexpr std::uint8_t kMarkSkipped = 0;
constexpr std::uint8_t kMarkPending = 4;

struct Session {
  FlightConfig cfg;
  SensorSim sim;
  Channel chan;
  Pipeline pipe;
  Parser tap;       // a second parser on the same bytes, so the raw readings can be plotted
  Rng burst_rng;

  bool abort = false;
  bool fault_used = false;
  bool done = false;
  std::uint64_t frames = 0, bytes = 0;
  std::vector<double> truth_h{0.0}, truth_v{0.0};
  ErrorStats err;
  double sum_h = 0, sum_v = 0;
  std::optional<std::uint32_t> scored_us;

  std::vector<std::uint8_t> rx;       // bytes delivered in the current tick
  std::vector<std::uint8_t> burst;    // extra garbage waiting to be delivered
  std::vector<std::uint8_t> history;
  std::vector<double> samples;        // kSampleFields per row, since the last ft_advance
  std::vector<double> readings;       // kReadingFields per row, since the last ft_advance

  explicit Session(const FlightConfig& c)
      : cfg(c), sim(c.sim), chan(c.channel, channel_seed(0)), pipe(c.pipeline), burst_rng(c.sim.seed ^ 0xB0057ull) {}

  // At tick 0 this is the seed run_flight() uses. A Channel cannot change its rates, so a
  // live change needs a new one, and the tick keeps it from replaying the same draws.
  std::uint64_t channel_seed(std::uint64_t tick) const {
    return cfg.sim.seed * 7919u + 13u + tick * 0x9E3779B97F4A7C15ull;
  }
};

std::unique_ptr<Session> g;
std::vector<double> out_state, out_transitions;
std::vector<std::uint8_t> out_bytes, out_marks;

struct Score { double t, h, v; };

// Truth at the time stamp of the newest data the filter used, as run_flight() scores it.
std::optional<Score> truth_at_estimate(const Session& s) {
  const auto us = s.pipe.est_time_us();
  if (!s.pipe.cal_done() || !us) return std::nullopt;
  const auto idx = static_cast<std::size_t>(std::llround(*us * 1e-6 / s.cfg.sim.dt));
  if (idx >= s.truth_h.size()) return std::nullopt;
  return Score{*us * 1e-6, s.truth_h[idx], s.truth_v[idx]};
}

void score(Session& s) {
  const auto at = truth_at_estimate(s);
  if (!at || s.scored_us == s.pipe.est_time_us()) return;
  s.scored_us = s.pipe.est_time_us();
  if (s.sim.truth().touchdown_t >= 0) return;
  const double eh = s.pipe.kf().alt() - at->h, ev = s.pipe.kf().vel() - at->v;
  s.sum_h += eh * eh;
  s.sum_v += ev * ev;
  s.err.max_alt = std::max(s.err.max_alt, std::fabs(eh));
  s.err.max_vel = std::max(s.err.max_vel, std::fabs(ev));
  ++s.err.samples;
}

void record_readings(Session& s) {
  for (const Packet& p : s.tap.feed(s.rx)) {
    const double t = p.t_us * 1e-6;
    if (const auto* b = std::get_if<BaroData>(&p.data))
      s.readings.insert(s.readings.end(),
                        {2.0, t, height_from_pressure(static_cast<double>(b->pressure_pa), kSeaLevelPa), 0.0});
    else if (const auto* gps = std::get_if<GpsData>(&p.data); gps && gps->fix >= 3)
      s.readings.insert(s.readings.end(),
                        {3.0, t, static_cast<double>(gps->alt_m), -static_cast<double>(gps->vel_down_mps)});
  }
}

void record_sample(Session& s) {
  const Truth& tr = s.sim.truth();
  const auto at = truth_at_estimate(s).value_or(Score{-1, 0, 0});
  const auto& P = s.pipe.kf().cov();
  s.samples.insert(s.samples.end(),
                   {tr.t, tr.h, tr.v, s.pipe.kf().alt(), s.pipe.kf().vel(), std::sqrt(P[0][0]), std::sqrt(P[1][1]),
                    at.t, at.h, at.v, static_cast<double>(s.pipe.mode())});
}

void tick(Session& s) {
  const auto frames = s.sim.step();
  const Truth& tr = s.sim.truth();
  s.truth_h.push_back(tr.h);
  s.truth_v.push_back(tr.v);

  s.rx.clear();
  s.rx.swap(s.burst);
  for (const auto& f : frames) {
    ++s.frames;
    s.bytes += f.size();
    s.chan.transmit(f, s.rx);
  }
  s.pipe.step(tr.t, s.rx, tr.t >= s.cfg.arm_time_s, false, s.abort);

  score(s);
  record_readings(s);
  if (s.sim.tick() % kSampleEvery == 0) record_sample(s);

  s.history.insert(s.history.end(), s.rx.begin(), s.rx.end());
  if (s.history.size() > kByteHistory)
    s.history.erase(s.history.begin(), s.history.end() - static_cast<std::ptrdiff_t>(kByteHistory));

  s.done = (tr.touchdown_t >= 0 && tr.t >= tr.touchdown_t + s.cfg.tail_s) || tr.t >= s.cfg.max_time_s;
}

// Length of the valid frame at the start of `b`, 0 if there is none, or b.size() + 1 if
// more bytes are needed to tell. Same rule as Parser::feed().
std::size_t frame_length(std::span<const std::uint8_t> b) {
  if (b[0] != kSync0 || (b.size() > 1 && b[1] != kSync1)) return 0;
  if (b.size() < kHeaderSize) return b.size() + 1;
  const auto type = packet_type_from_byte(b[2]);
  if (!type || b[3] != payload_size(*type)) return 0;
  const std::size_t total = kHeaderSize + payload_size(*type) + kCrcSize;
  if (b.size() < total) return b.size() + 1;
  return decode_frame(b.first(total)) ? total : 0;
}

}  // namespace

extern "C" {

// Starts a new flight on the given link. Returns 0 if params/tuned.txt did not parse.
int ft_reset(double seed, double loss, double corrupt, double truncate, double duplicate, double reorder,
             double garbage) {
  FlightConfig cfg;
  if (!cfg.pipeline.est.parse(kTunedParams)) return 0;
  cfg.sim.seed = static_cast<std::uint64_t>(seed);
  cfg.channel = {loss, corrupt, truncate, duplicate, reorder, garbage};
  g = std::make_unique<Session>(cfg);
  return 1;
}

// Changes the link from the next frame on. A frame the old channel was holding back is lost.
void ft_set_channel(double loss, double corrupt, double truncate, double duplicate, double reorder, double garbage) {
  g->cfg.channel = {loss, corrupt, truncate, duplicate, reorder, garbage};
  g->chan = Channel(g->cfg.channel, g->channel_seed(g->sim.tick()));
}

// Puts n random bytes on the link ahead of the next frame.
void ft_burst(int n) {
  for (int i = 0; i < n; ++i) g->burst.push_back(static_cast<std::uint8_t>(g->burst_rng.below(256)));
}

// Starts the simulator's own sensor fault now. SensorSim takes its one fault at construction, so
// this builds a second simulator with the fault set and replays it to the present. The draws
// before the fault are the same, so the flight so far is too. Returns the fault start time,
// or -1 if this flight already had its fault.
double ft_fault(int sensor, int kind, double duration_s) {
  if (g->fault_used) return -1;
  g->fault_used = true;
  const double start = g->sim.truth().t + 0.5 * g->cfg.sim.dt;
  g->cfg.sim.fault = {static_cast<Sensor>(sensor), static_cast<FaultKind>(kind), start, duration_s};
  SensorSim next(g->cfg.sim);
  while (next.tick() < g->sim.tick()) next.step();
  g->sim = next;
  return start;
}

void ft_abort() { g->abort = true; }

// Runs up to n ticks of 5 ms. Returns 1 once the flight is over.
int ft_advance(int n) {
  g->samples.clear();
  g->readings.clear();
  for (int i = 0; i < n && !g->done; ++i) tick(*g);
  return g->done ? 1 : 0;
}

const double* ft_samples() { return g->samples.data(); }
int ft_sample_count() { return static_cast<int>(g->samples.size() / kSampleFields); }
const double* ft_readings() { return g->readings.data(); }
int ft_reading_count() { return static_cast<int>(g->readings.size() / kReadingFields); }

// Field order is mirrored by STATE_FIELDS in web/receiver.js.
const double* ft_state() {
  const Truth& tr = g->sim.truth();
  const ParserStats p = g->pipe.parser_stats();
  const PipelineCounters& c = g->pipe.counters();
  const FlightProfile& profile = g->cfg.sim.profile;
  const double n = g->err.samples ? static_cast<double>(g->err.samples) : 1.0;
  const auto u = [](std::uint64_t v) { return static_cast<double>(v); };
  out_state = {tr.t, u(g->sim.tick()), static_cast<double>(g->pipe.mode()),
               static_cast<double>(g->pipe.fsm().safe_reason()), g->pipe.cal_done() ? 1.0 : 0.0,
               profile.launch_s, profile.launch_s + profile.boost_s, tr.apogee_t, tr.apogee_h, tr.touchdown_t,
               u(g->frames), u(g->bytes),
               u(p.packets_ok), u(p.crc_errors), u(p.bad_headers), u(p.skipped_bytes), u(p.duplicates), u(p.stale),
               u(p.seq_missing), u(p.seq_restarts),
               u(c.invalid_imu), u(c.invalid_baro), u(c.invalid_gps),
               u(g->err.samples), std::sqrt(g->sum_h / n), std::sqrt(g->sum_v / n), g->err.max_alt, g->err.max_vel};
  return out_state.data();
}
int ft_state_size() { return static_cast<int>(out_state.size()); }

// Four doubles per transition: time, from, to, reason.
const double* ft_transitions() {
  out_transitions.clear();
  for (const Transition& t : g->pipe.fsm().transitions())
    out_transitions.insert(out_transitions.end(), {t.t, static_cast<double>(t.from), static_cast<double>(t.to),
                                                   static_cast<double>(t.reason)});
  return out_transitions.data();
}
int ft_transition_count() { return static_cast<int>(g->pipe.fsm().transitions().size()); }

// Newest received bytes. ft_byte_marks() then says which frame each one belongs to.
const std::uint8_t* ft_bytes() {
  const std::span<const std::uint8_t> h(g->history);
  out_marks.assign(h.size(), kMarkSkipped);
  for (std::size_t i = 0; i < h.size();) {
    const std::size_t len = frame_length(h.subspan(i));
    if (len > h.size() - i) {
      std::fill(out_marks.begin() + static_cast<std::ptrdiff_t>(i), out_marks.end(), kMarkPending);
      break;
    }
    for (std::size_t k = 0; k < len; ++k) out_marks[i + k] = h[i + 2];
    i += len ? len : 1;
  }
  const std::size_t from = h.size() > kByteView ? h.size() - kByteView : 0;
  out_bytes.assign(h.begin() + static_cast<std::ptrdiff_t>(from), h.end());
  out_marks.erase(out_marks.begin(), out_marks.begin() + static_cast<std::ptrdiff_t>(from));
  return out_bytes.data();
}
const std::uint8_t* ft_byte_marks() { return out_marks.data(); }
int ft_byte_count() { return static_cast<int>(out_bytes.size()); }

}  // extern "C"
