// Runs run_flight() natively with the tuned parameters and prints one JSON object per
// case, at full precision. wasm/parity_test.mjs compares the WASM build to it.
//   ft_native_reference PARAMS_FILE < cases
// One case per line: seed loss corrupt truncate duplicate reorder garbage sensor kind start_s duration_s
#include <cstdio>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "ft/flight.hpp"

using namespace ft;

int main(int argc, char** argv) {
  if (argc != 2) { std::cerr << "usage: ft_native_reference PARAMS_FILE < cases\n"; return 2; }
  std::ifstream f(argv[1]);
  std::stringstream text;
  text << f.rdbuf();
  EstimatorParams est;
  if (!f || !est.parse(text.str())) { std::cerr << "cannot read " << argv[1] << "\n"; return 2; }

  std::string line;
  while (std::getline(std::cin, line)) {
    FlightConfig cfg;
    cfg.pipeline.est = est;
    auto& c = cfg.channel;
    int sensor = 0, kind = 0;
    std::istringstream in(line);
    if (!(in >> cfg.sim.seed >> c.loss >> c.corrupt >> c.truncate >> c.duplicate >> c.reorder >> c.garbage >>
          sensor >> kind >> cfg.sim.fault.start_s >> cfg.sim.fault.duration_s)) {
      std::cerr << "bad case: " << line << "\n";
      return 2;
    }
    cfg.sim.fault.sensor = static_cast<Sensor>(sensor);
    cfg.sim.fault.kind = static_cast<FaultKind>(kind);

    const FlightResult r = run_flight(cfg);
    std::printf("{\"transitions\":[");
    for (std::size_t i = 0; i < r.transitions.size(); ++i) {
      const auto& t = r.transitions[i];
      std::printf("%s{\"t\":%.17g,\"from\":\"%s\",\"to\":\"%s\",\"reason\":\"%s\"}", i ? "," : "", t.t,
                  to_string(t.from), to_string(t.to), to_string(t.reason));
    }
    const auto u = [](std::uint64_t v) { return static_cast<unsigned long long>(v); };
    const auto& p = r.parser;
    std::printf("],\"counts\":{\"framesSent\":%llu,\"bytesSent\":%llu,\"packetsOk\":%llu,\"crcErrors\":%llu,"
                "\"badHeaders\":%llu,\"skippedBytes\":%llu,\"duplicates\":%llu,\"stale\":%llu,\"seqMissing\":%llu,"
                "\"seqRestarts\":%llu,\"invalidImu\":%llu,\"invalidBaro\":%llu,\"invalidGps\":%llu,\"errSamples\":%llu},",
                u(r.frames_sent), u(r.bytes_sent), u(p.packets_ok), u(p.crc_errors), u(p.bad_headers),
                u(p.skipped_bytes), u(p.duplicates), u(p.stale), u(p.seq_missing), u(p.seq_restarts),
                u(r.counters.invalid_imu), u(r.counters.invalid_baro), u(r.counters.invalid_gps), u(r.err.samples));
    std::printf("\"errors\":{\"rmseAlt\":%.17g,\"rmseVel\":%.17g,\"maxAlt\":%.17g,\"maxVel\":%.17g}}\n",
                r.err.rmse_alt, r.err.rmse_vel, r.err.max_alt, r.err.max_vel);
  }
  return 0;
}
