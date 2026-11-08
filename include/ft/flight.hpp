#pragma once
#include <functional>
#include <vector>

#include "ft/pipeline.hpp"
#include "ft/sim.hpp"

namespace ft {

struct FlightConfig {
  SimConfig sim;
  ChannelConfig channel;
  PipelineConfig pipeline;
  double arm_time_s = 3.5;   // operator arm command goes high at this time
  double abort_time_s = -1;  // abort command goes high at this time (negative = never)
  double tail_s = 5.0;       // keep running this long after the vehicle touches down
  double max_time_s = 600.0;
};

struct ErrorStats {
  std::uint64_t samples = 0;
  double rmse_alt = 0, rmse_vel = 0, max_alt = 0, max_vel = 0;
};

struct FlightResult {
  std::vector<Transition> transitions;
  ErrorStats err;           // estimator vs truth, from calibration to touchdown
  ParserStats parser;
  PipelineCounters counters;
  double truth_launch_s = 0, truth_burnout_s = 0, truth_apogee_s = 0, truth_landed_s = -1;
  double truth_apogee_m = 0;
  double end_s = 0;
  std::uint64_t frames_sent = 0;
  std::uint64_t bytes_sent = 0;
};

// One row per estimator update, for plotting and debugging.
struct TraceRow {
  double t, truth_alt, truth_vel, est_alt, est_vel, est_bias;
  Mode mode;
};
using TraceSink = std::function<void(const TraceRow&)>;

FlightResult run_flight(const FlightConfig& cfg, const TraceSink& sink = nullptr);

}  // namespace ft
