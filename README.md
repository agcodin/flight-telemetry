# flight-telemetry

A small flight-software-style project in C++20. A simulated rocket sends IMU, barometer and GPS packets over a lossy link. A receiver parses the byte stream, estimates altitude and vertical velocity with a Kalman filter, and drives a flight-mode state machine. A Python script fits the filter's noise parameters from simulated flights.

Everything here runs on a simulator. There is no hardware, no real radio and no real flight data. Every number in this README comes from a run of the code in this repository, and the commands to repeat each run are listed below.

## Architecture

```
 SensorSim (truth model + IMU 100 Hz, baro 25 Hz, GPS 5 Hz, noise, bias walk)
      |  one frame per sample: sync | type | len | seq | t_us | payload | CRC16
      v
 Channel  (loss, bit flips, truncation, duplicates, reordering, garbage bytes)
      |  raw byte stream
      v
 Parser   (resync on sync bytes, length + CRC check, seq window: duplicate / stale / gap)
      |  clean, in-order Packet objects
      v
 Pipeline
   |- range checks (NaN, inf, out of range) -> consecutive-bad counter
   |- receive-time watchdogs per sensor      -> timeout flags
   |- ground calibration (baro reference pressure, accel bias, GPS reference)
   |- AltitudeKf  [altitude, velocity, accel bias]; IMU = input, baro + GPS = measurements
   '- IMU specific-force EMA
      |  FsmInput {t, alt, vel, force, cal_done, arm_cmd, timeouts, bad_data}
      v
 FlightFsm  PREFLIGHT -> ARMED -> BOOST -> COAST -> DESCENT -> LANDED
                 any pre-landing state --fault--> SAFE
```

| Path | Contents |
|---|---|
| `include/ft/packet.hpp`, `src/packet.cpp` | wire format, encode, strict single-frame decode |
| `include/ft/crc.hpp` | constexpr CRC-16/CCITT-FALSE |
| `include/ft/parser.hpp`, `src/parser.cpp` | streaming parser and sequence tracker |
| `include/ft/sim.hpp`, `src/sim.cpp` | truth model, sensor model, fault injection, lossy channel |
| `include/ft/estimator.hpp`, `src/estimator.cpp` | 3-state Kalman filter |
| `include/ft/fsm.hpp`, `src/fsm.cpp` | flight-mode state machine |
| `include/ft/pipeline.hpp`, `src/pipeline.cpp` | validation, watchdogs, calibration, glue |
| `include/ft/flight.hpp`, `src/flight.cpp` | closed-loop flight runner and error scoring |
| `apps/flight_sim.cpp` | CLI, single flights, CSV trace, batch `--eval` |
| `tests/` | unit, end-to-end and fault-injection tests (58 cases) |
| `fuzz/parser_fuzz.cpp` | random-bytes harness plus a libFuzzer entry point |
| `python/tune_estimator.py` | noise-parameter fit |
| `params/tuned.txt`, `results/tuning_results.json` | output of the fit |

## Wire format

Little endian. One sequence counter is shared by all sensors.

```
[0..1] A5 5A   [2] type (1 IMU, 2 baro, 3 GPS)   [3] payload length (fixed per type)
[4..5] seq u16   [6..9] t_us u32   [10..] payload   [last 2] CRC-16 over bytes 2..end of payload
```

| Type | Payload | Frame size |
|---|---|---|
| IMU | 6 x float32 (accel xyz, gyro xyz) | 36 bytes |
| Baro | pressure Pa, temperature C (2 x float32) | 20 bytes |
| GPS | lat, lon (int32 1e-7 deg), alt, vel_down (float32), fix, sats | 30 bytes |

## Parser behaviour

| Input problem | What happens |
|---|---|
| Garbage or noise between frames | bytes skipped until the next `A5 5A`, counted in `skipped_bytes` |
| Unknown type or wrong length field | one byte skipped, counted as `bad_headers` |
| Bad CRC | one byte skipped (the length field of a failed frame is not trusted) so a valid frame inside the damaged span is still found |
| Truncated frame | waits for more bytes. If the next frame follows instead, the CRC fails and the parser resyncs |
| Duplicate (same seq seen in the last 64) | dropped, counted |
| Out of order (older than the newest packet) | dropped as stale, and the gap it filled is no longer counted as missing |
| Missing sequence numbers | counted in `seq_missing` |
| Jump of more than 1000 in either direction | treated as a sender restart and accepted |

Late packets are dropped on purpose because the estimator needs time-ordered data. There is no reorder buffer. The parser holds fewer than 36 bytes (the largest frame) between calls.

## Flight modes

Every threshold below must hold continuously for its hold time, so one noisy sample never changes the mode.

| Transition | Condition |
|---|---|
| PREFLIGHT to ARMED | calibration done and arm command high |
| ARMED to PREFLIGHT | arm command released |
| ARMED to BOOST | filtered specific force above 2 g for 0.1 s |
| BOOST to COAST | specific force below 0.5 g for 0.1 s |
| COAST to DESCENT | estimated velocity at or below 0 for 0.5 s |
| DESCENT to LANDED | estimated height at or below 10 m and speed below 2 m/s for 2 s |
| any state except LANDED and SAFE, to SAFE | IMU silent for 0.5 s, baro silent for 1 s, or 3 consecutive invalid IMU or baro samples |
| SAFE to PREFLIGHT | reset command, no active fault, vehicle on the ground |

SAFE is latched. LANDED is terminal and ignores later faults. GPS is advisory, so a GPS dropout or invalid GPS value drops that sample and never causes SAFE. SAFE in flight only records the fault. This project does not model a recovery response such as deploying a parachute.

## Build and test

Needs CMake 3.20+ and a C++20 compiler (tested with Apple clang 21 on macOS).

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
ctest --test-dir build --output-on-failure
```

Sanitizer build and the fuzz harness:

```bash
cmake -S . -B build-asan -DFT_SANITIZE=ON -DCMAKE_BUILD_TYPE=Debug
cmake --build build-asan -j
ctest --test-dir build-asan --output-on-failure
./build-asan/parser_fuzz 100000 1          # iterations, seed
```

Apple's bundled clang has no libFuzzer, so the fuzz run above is the self-contained random harness. A libFuzzer target exists (`-DFT_LIBFUZZER=ON`, needs a clang that ships libFuzzer) but I have not built or run it.

Run a flight and refit the filter:

```bash
./build/flight_sim --seed 1 --params params/tuned.txt --trace flight.csv
./build/flight_sim --eval 101 140 --params params/tuned.txt     # batch RMSE over seeds
python3 python/tune_estimator.py                                 # needs numpy
```

## Measured results

All numbers come from the macOS arm64 build above. The "harsh" link drops 3% of frames, flips 1 to 3 bits in 2%, truncates 1%, duplicates 2%, delays 2% behind the next frame and inserts garbage before 0.5%. These rates are chosen to stress the parser and do not come from any real radio.

### Nominal flight (seed 1, harsh link)

The simulated vehicle burns for 2.5 s at 60 m/s^2 net acceleration, coasts to a 1334.7 m apogee at t = 23.80 s, free falls 2 s, descends under a parachute at about 8 m/s, and touches down at t = 187.99 s.

| Event | Truth | FSM transition | Latency |
|---|---|---|---|
| Launch | 6.000 s | ARMED to BOOST at 6.115 s | 0.115 s |
| Burnout | 8.500 s | BOOST to COAST at 8.710 s | 0.210 s |
| Apogee | 23.80 s | COAST to DESCENT at 24.315 s | 0.52 s |
| Touchdown | 187.99 s | DESCENT to LANDED at 190.025 s | 2.04 s |

Seeds 2 and 3 are within 0.03 s of these numbers for BOOST, COAST and DESCENT. The mode sequence ARMED, BOOST, COAST, DESCENT, LANDED came out correctly in all 40 harsh-link flights with seeds 101 to 140 for naive, fitted and oracle parameters.

On that harsh link in seed 1 the parser received 25,087 frames' worth of traffic (820,164 bytes sent) and delivered 23,187 packets (92.4%), after rejecting 597 CRC failures, 67 bad headers, 454 duplicates and 436 stale packets, with 1,464 sequence gaps left unfilled.

### Estimator accuracy and the tuning step

The filter has five noise parameters. `python/tune_estimator.py` runs Nelder-Mead in log10 space against `flight_sim --eval`, minimising RMSE against simulator truth on 16 training flights (seeds 1 to 16). It used 93 objective evaluations and about 13 seconds. Results below are on 40 held-out flights (seeds 101 to 140), harsh link.

- **Baseline** is the untuned default, every sigma set to 1.0.
- **Tuned** is the fitted result in `params/tuned.txt`.
- **Oracle** is the filter given the simulator's true noise values converted by hand. It is a reference point, not something a real system would have.

| Held-out, noise x1 | RMSE alt | RMSE vel | Worst alt error | Worst vel error |
|---|---|---|---|---|
| Baseline | 0.403 m | 0.422 m/s | 1.70 m | 2.41 m/s |
| Tuned | 0.210 m | 0.055 m/s | 0.86 m | 1.36 m/s |
| Oracle | 0.209 m | 0.057 m/s | 1.20 m | 1.35 m/s |

| Held-out, noise x2 (sensors twice as noisy, parameters not refit) | RMSE alt | RMSE vel | Worst alt error | Worst vel error |
|---|---|---|---|---|
| Baseline | 0.804 m | 0.843 m/s | 3.42 m | 4.82 m/s |
| Tuned | 0.414 m | 0.096 m/s | 1.62 m | 1.37 m/s |
| Oracle (scaled x2) | 0.406 m | 0.093 m/s | 1.70 m | 1.35 m/s |

Fitting cut altitude RMSE by 48% and velocity RMSE by 87% at the noise level it was fit on, and by 49% and 89% at double noise. Fitted values were `sigma_accel` 0.61, `sigma_bias` 0.0054, `sigma_baro` 2.57, `sigma_gps_alt` 15.6 and `sigma_gps_vel` 0.54. They land near the oracle in overall error, but individual parameters differ (the fit mostly ignores GPS altitude). That suggests the five parameters are only loosely identified from RMSE alone. The search was run once from one starting point, so I cannot say the result is the global optimum.

The largest velocity error in the fitted runs (1.36 m/s, seed 136) happens right after burnout at t = 8.5 s. I did not investigate it further.

### Stated bounds checked by the tests

| Test | Bound | Measured worst case |
|---|---|---|
| Naive params, harsh link, seeds 1 to 10 | RMSE < 1.0 m and 1.0 m/s, max < 4 m and 4 m/s | max 1.70 m and 2.41 m/s over seeds 101 to 140 |
| Fitted params, harsh link, seeds 201 to 210 (unseen) | RMSE < 0.4 m and 0.15 m/s, max < 2 m and 3 m/s | RMSE 0.21 m and 0.055 m/s, max 0.86 m and 1.36 m/s over seeds 101 to 140 |

The bounds are roughly twice the measured worst case. They detect regressions, they are not derived from theory.

### Tests and sanitizers

- 58 test cases pass in the Release build and in the ASan + UBSan build. Mutating the FSM hold timer or the duplicate check made the suite fail, so the tests do detect those faults.
- Parser tests cover truncation, CRC corruption, bad length, duplicates, out-of-order, sequence wraparound, sender restart, false sync inside payloads, byte-at-a-time feeding and byte accounting.
- FSM tests cover every forward transition, the disarm path, short-spike rejection, each of PREFLIGHT, ARMED, BOOST, COAST and DESCENT going to SAFE on each of the three fault types, SAFE latching, guarded reset, and LANDED ignoring faults.
- End-to-end fault tests inject IMU and baro dropouts and bad values at known times and check the SAFE reason and the timing against the watchdog limits.
- Fuzz, ASan + UBSan, `parser_fuzz 100000 1`: 100,000 inputs (42.1 MB) with no crash, sanitizer report or invariant violation. The inputs reached 671,579 delivered packets, 112,344 CRC errors, 247,297 bad headers, 1,676 duplicates, 3,765 stale packets and 240,154 sequence restarts. Checked invariants are bounded buffering, exact byte accounting, round-trip of every delivered packet, and identical output whether the data arrives whole, byte by byte or in 7-byte chunks.

## Limitations

- The simulator is one-dimensional vertical motion with no drag, no wind, no attitude and no thrust curve. The barometer model is the same ISA formula the estimator inverts, so there is no model mismatch there. Real accuracy would be worse.
- Calibration assumes the vehicle is stationary for the first two seconds and does not check that it is.
- Sensor measurements are applied at the filter's current time, with no latency compensation.
- Tuning uses simulator truth. On a vehicle you would need a reference trajectory, for example from a better sensor or a recorded flight.
- The corruption model flips at most 3 bits per frame. CRC-16 detects all such errors at these frame lengths, so the end-to-end tests never see a corrupted frame pass the CRC. The fuzz harness covers arbitrary byte patterns separately.
- The CI workflow in `.github/workflows/ci.yml` builds on Linux and macOS, runs the sanitizer build and re-runs the tuning. It has not been run yet, because nothing has been pushed to GitHub.
