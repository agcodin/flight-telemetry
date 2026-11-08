#include "ft/flight.hpp"

#include <algorithm>
#include <cmath>

namespace ft {

FlightResult run_flight(const FlightConfig& cfg, const TraceSink& sink) {
  SensorSim sim(cfg.sim);
  Channel chan(cfg.channel, cfg.sim.seed * 7919u + 13u);
  Pipeline pipe(cfg.pipeline);

  FlightResult res;
  res.truth_launch_s = cfg.sim.profile.launch_s;
  res.truth_burnout_s = cfg.sim.profile.launch_s + cfg.sim.profile.boost_s;

  // Truth indexed by tick so the estimate can be compared at its own timestamp.
  std::vector<double> truth_h{0.0}, truth_v{0.0};
  double sum_ah = 0, sum_vv = 0;
  std::uint32_t last_scored_us = 0;
  bool scored_any = false;

  std::vector<std::uint8_t> rx;
  for (;;) {
    const auto frames = sim.step();
    const Truth& tr = sim.truth();
    truth_h.push_back(tr.h);
    truth_v.push_back(tr.v);

    rx.clear();
    for (const auto& f : frames) {
      ++res.frames_sent;
      res.bytes_sent += f.size();
      chan.transmit(f, rx);
    }
    pipe.step(tr.t, rx, tr.t >= cfg.arm_time_s, false,
              cfg.abort_time_s >= 0 && tr.t >= cfg.abort_time_s);

    if (pipe.cal_done() && pipe.est_time_us()) {
      const std::uint32_t us = *pipe.est_time_us();
      if (!scored_any || us != last_scored_us) {
        const auto idx = static_cast<std::size_t>(std::llround(us * 1e-6 / cfg.sim.dt));
        if (idx < truth_h.size()) {
          const double eh = pipe.kf().alt() - truth_h[idx];
          const double ev = pipe.kf().vel() - truth_v[idx];
          if (tr.touchdown_t < 0) {  // the impact is not part of the scored flight
            sum_ah += eh * eh;
            sum_vv += ev * ev;
            res.err.max_alt = std::max(res.err.max_alt, std::fabs(eh));
            res.err.max_vel = std::max(res.err.max_vel, std::fabs(ev));
            ++res.err.samples;
          }
          if (sink) sink({us * 1e-6, truth_h[idx], truth_v[idx], pipe.kf().alt(), pipe.kf().vel(),
                          pipe.kf().bias(), pipe.mode()});
        }
        last_scored_us = us;
        scored_any = true;
      }
    }

    if (tr.touchdown_t >= 0 && res.truth_landed_s < 0) res.truth_landed_s = tr.touchdown_t;
    res.end_s = tr.t;
    if (res.truth_landed_s >= 0 && tr.t >= res.truth_landed_s + cfg.tail_s) break;
    if (tr.t >= cfg.max_time_s) break;
  }

  if (res.err.samples > 0) {
    res.err.rmse_alt = std::sqrt(sum_ah / static_cast<double>(res.err.samples));
    res.err.rmse_vel = std::sqrt(sum_vv / static_cast<double>(res.err.samples));
  }
  res.transitions = pipe.fsm().transitions();
  res.parser = pipe.parser_stats();
  res.counters = pipe.counters();
  res.truth_apogee_s = sim.truth().apogee_t;
  res.truth_apogee_m = sim.truth().apogee_h;
  return res;
}

}  // namespace ft
