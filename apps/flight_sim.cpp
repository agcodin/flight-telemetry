// Runs simulated flights and prints results.
//   flight_sim [--seed N] [--noise S] [--channel clean|harsh] [--params FILE|k=v,...]
//              [--trace out.csv] [--eval FIRST LAST [--per-flight]]
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "ft/flight.hpp"

using namespace ft;

namespace {

bool load_params(const std::string& arg, EstimatorParams& p) {
  std::ifstream f(arg);
  if (f) {
    std::stringstream ss;
    ss << f.rdbuf();
    return p.parse(ss.str());
  }
  return p.parse(arg);
}

bool full_sequence(const FlightResult& r) {
  static const Mode want[] = {Mode::Armed, Mode::Boost, Mode::Coast, Mode::Descent, Mode::Landed};
  if (r.transitions.size() != 5) return false;
  for (std::size_t i = 0; i < 5; ++i)
    if (r.transitions[i].to != want[i]) return false;
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  FlightConfig cfg;
  cfg.channel = ChannelConfig::harsh();
  std::string trace_path;
  std::uint64_t first = 0, last = 0;
  bool eval = false, per_flight = false;

  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto need = [&](int n) {
      if (i + n >= argc) { std::cerr << "missing value for " << a << "\n"; std::exit(2); }
    };
    if (a == "--seed") { need(1); cfg.sim.seed = std::stoull(argv[++i]); }
    else if (a == "--noise") { need(1); cfg.sim.noise.scale = std::stod(argv[++i]); }
    else if (a == "--channel") {
      need(1);
      const std::string c = argv[++i];
      if (c == "clean") cfg.channel = ChannelConfig::clean();
      else if (c == "harsh") cfg.channel = ChannelConfig::harsh();
      else { std::cerr << "unknown channel " << c << "\n"; return 2; }
    }
    else if (a == "--params") {
      need(1);
      if (!load_params(argv[++i], cfg.pipeline.est)) { std::cerr << "bad --params\n"; return 2; }
    }
    else if (a == "--trace") { need(1); trace_path = argv[++i]; }
    else if (a == "--per-flight") per_flight = true;
    else if (a == "--eval") { need(2); eval = true; first = std::stoull(argv[++i]); last = std::stoull(argv[++i]); }
    else { std::cerr << "unknown argument " << a << "\n"; return 2; }
  }

  if (eval) {
    double sa = 0, sv = 0, ma = 0, mv = 0;
    int ok = 0, n = 0;
    for (std::uint64_t s = first; s <= last; ++s) {
      cfg.sim.seed = s;
      const auto r = run_flight(cfg);
      if (per_flight)
        std::printf("FLIGHT seed=%llu rmse_alt=%.4f rmse_vel=%.4f max_alt=%.3f max_vel=%.3f sequence_ok=%d\n",
                    static_cast<unsigned long long>(s), r.err.rmse_alt, r.err.rmse_vel, r.err.max_alt,
                    r.err.max_vel, full_sequence(r) ? 1 : 0);
      sa += r.err.rmse_alt * r.err.rmse_alt;
      sv += r.err.rmse_vel * r.err.rmse_vel;
      ma = std::max(ma, r.err.max_alt);
      mv = std::max(mv, r.err.max_vel);
      ok += full_sequence(r) ? 1 : 0;
      ++n;
    }
    // Pooled RMSE: root of the mean of per-flight MSE (flights have near-equal length).
    std::printf("EVAL flights=%d sequence_ok=%d rmse_alt=%.4f rmse_vel=%.4f max_alt=%.3f max_vel=%.3f\n",
                n, ok, std::sqrt(sa / n), std::sqrt(sv / n), ma, mv);
    return 0;
  }

  std::ofstream trace;
  if (!trace_path.empty()) {
    trace.open(trace_path);
    trace << "t,truth_alt,truth_vel,est_alt,est_vel,est_bias,mode\n";
  }
  const auto r = run_flight(cfg, trace.is_open() ? TraceSink([&](const TraceRow& row) {
    trace << row.t << ',' << row.truth_alt << ',' << row.truth_vel << ',' << row.est_alt << ','
          << row.est_vel << ',' << row.est_bias << ',' << to_string(row.mode) << '\n';
  }) : TraceSink());

  std::printf("seed %llu, %.1f s simulated, %llu frames, %llu bytes\n",
              static_cast<unsigned long long>(cfg.sim.seed), r.end_s,
              static_cast<unsigned long long>(r.frames_sent), static_cast<unsigned long long>(r.bytes_sent));
  for (const auto& t : r.transitions)
    std::printf("  t=%8.3f  %-9s -> %-9s%s%s\n", t.t, to_string(t.from), to_string(t.to),
                t.to == Mode::Safe ? "  reason=" : "", t.to == Mode::Safe ? to_string(t.reason) : "");
  std::printf("truth: apogee %.1f m at t=%.2f s, touchdown t=%.2f s\n", r.truth_apogee_m, r.truth_apogee_s,
              r.truth_landed_s);
  std::printf("estimator error: rmse alt %.3f m, vel %.3f m/s, max alt %.3f m, max vel %.3f m/s (%llu samples)\n",
              r.err.rmse_alt, r.err.rmse_vel, r.err.max_alt, r.err.max_vel,
              static_cast<unsigned long long>(r.err.samples));
  const auto& p = r.parser;
  std::printf("parser: ok %llu, crc_err %llu, bad_hdr %llu, dup %llu, stale %llu, missing %llu, skipped_bytes %llu\n",
              (unsigned long long)p.packets_ok, (unsigned long long)p.crc_errors, (unsigned long long)p.bad_headers,
              (unsigned long long)p.duplicates, (unsigned long long)p.stale, (unsigned long long)p.seq_missing,
              (unsigned long long)p.skipped_bytes);
  return 0;
}
