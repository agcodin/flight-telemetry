# flight-telemetry

[![ci](https://github.com/agcodin/flight-telemetry/actions/workflows/ci.yml/badge.svg)](https://github.com/agcodin/flight-telemetry/actions/workflows/ci.yml)

A small flight-software-style project in C++20. A simulated rocket sends IMU, barometer and GPS packets over a lossy link. A receiver parses the byte stream, estimates altitude and vertical velocity with a Kalman filter, and drives a flight-mode state machine. A Python script fits the filter's noise parameters from simulated flights.

Everything here runs on a simulator. There is no hardware, no real radio and no real flight data. Every number in this README comes from a run of the code in this repository, and the commands to repeat each run are listed below.

**Live demo: <https://agcodin.github.io/flight-telemetry/>.** It runs the same C++ receiver in the browser as WebAssembly, on a simulated flight, and lets you damage the link while it flies.

[![Ground-station page during a simulated flight. The link has been set to lose 60% of frames and flip bits in 30%, and the estimate still follows the simulator truth.](docs/ground-station.png)](https://agcodin.github.io/flight-telemetry/)

## At a glance

- **What it shows:** binary telemetry framing with CRC and sequence numbers, a parser that survives garbage, truncation, duplicates and reordering, a Kalman filter fed by IMU, barometer and GPS, and a flight-mode state machine with fault handling.
- **Estimator result:** fitting its five noise parameters on simulated flights cut held-out altitude RMSE from 0.401 m to 0.206 m and velocity RMSE from 0.421 m/s to 0.054 m/s (mean over five independent fits, 40 held-out flights, details below).
- **Checks:** 67 tests in Release and under ASan + UBSan, a 100,000-input parser fuzz run with no violations, and CI on Linux and macOS.
- **Not shown:** anything on real hardware or real flight data. See Limitations and What I would do next.

Try it in about a minute (needs CMake 3.20+ and a C++20 compiler):

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/flight_sim --seed 1 --params params/tuned.txt     # prints the mode changes and estimator error
```

## Architecture

![Data flow from simulated sensors to the flight-mode state machine](docs/architecture.svg)

The same flow in more detail:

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
   |- abort command (level input)            -> SAFE
   |- receive-time watchdogs per sensor      -> timeout flags
   |- ground calibration (baro reference pressure, accel bias, GPS reference)
   |- AltitudeKf  [altitude, velocity, accel bias]; IMU = input, baro + GPS = measurements
   |               (baro/GPS first carry the state forward to their timestamp with the last IMU force)
   '- IMU specific-force EMA
      |  FsmInput {t, alt, vel, force, cal_done, arm_cmd, abort_cmd, timeouts, bad_data}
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
| `wasm/`, `web/` | browser build of the receiver, the ground-station page and the test that compares both builds |
| `tests/` | unit, end-to-end and fault-injection tests (67 cases) |
| `fuzz/parser_fuzz.cpp` | random-bytes harness plus a libFuzzer entry point |
| `python/tune_estimator.py` | noise-parameter fit (one training set) |
| `python/report_results.py` | five independent fits, scored per flight on the same held-out seeds |
| `params/tuned.txt`, `results/tuning_results.json`, `results/multiseed_results.json` | outputs of the two scripts |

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

![Flight-mode state machine](docs/modes.svg)

Every threshold below must hold continuously for its hold time, so one noisy sample never changes the mode.

| Transition | Condition |
|---|---|
| PREFLIGHT to ARMED | calibration done and arm command high |
| ARMED to PREFLIGHT | arm command released |
| ARMED to BOOST | filtered specific force above 2 g for 0.1 s |
| BOOST to COAST | specific force below 0.5 g for 0.1 s |
| COAST to DESCENT | estimated velocity at or below 0 for 0.5 s |
| DESCENT to LANDED | estimated height at or below 10 m and speed below 2 m/s for 2 s |
| any state except LANDED and SAFE, to SAFE | abort command, IMU silent for 0.5 s, baro silent for 1 s, or 3 consecutive invalid IMU or baro samples (checked in that priority order) |
| SAFE to PREFLIGHT | reset command, no active fault, abort released, vehicle on the ground |

SAFE is latched. LANDED is terminal and ignores later faults. GPS is advisory, so a GPS dropout or invalid GPS value drops that sample and never causes SAFE. SAFE in flight only records the fault, and an abort changes the mode but not the simulated vehicle, which keeps flying the same profile. This project does not model a recovery response such as cutting thrust or deploying a parachute.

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
./build/flight_sim --eval 101 140 --per-flight                   # one line per flight
python3 python/tune_estimator.py                                 # needs numpy
(cd python && python3 report_results.py ../build/flight_sim)     # five independent fits
```

## Browser build

The page at the top of this README runs the simulator, channel, parser, filter and state machine from `src/`, compiled with Emscripten and not modified. The filter uses the values in `params/tuned.txt`, which are compiled in.

- `wasm/binding.cpp` is a C interface that steps the flight in 5 ms ticks. It repeats the loop in `run_flight()` so that the page can stop between ticks, change the link and read the state.
- `web/` holds the page, in plain JavaScript with canvas plots and no framework.
- `wasm/parity_test.mjs` flies 29 cases through the WASM build and the native build. The cases cover 24 seeded flights on the harsh or clean link, two badly damaged links and three sensor faults. Mode order, SAFE reasons and all parser counts must be identical. Transition times may differ by one tick, and the RMSE and maximum errors by 0.001 m or m/s, for reasons given at the top of that file. On my machine (macOS arm64, Emscripten 7.0.2) the times were identical and the errors differed by less than 1e-12.

Changing the link during a flight starts a new `Channel` with the new rates, so a frame the old one was holding back is lost. The simulator supports one sensor fault per flight, and the page has the same limit.

Building it needs Emscripten and Node 22.7 or newer:

```bash
emcmake cmake -S . -B build-wasm -DCMAKE_BUILD_TYPE=Release
cmake --build build-wasm --target site
node wasm/parity_test.mjs build-wasm/site build/wasm/ft_native_reference   # needs the native build above
python3 -m http.server -d build-wasm/site 8000                             # then open http://localhost:8000
```

The `pages` workflow repeats the build and the comparison on Linux for every push, and deploys the page from `main` only if they pass.

## Measured results

All numbers come from the macOS arm64 build above. The "harsh" link drops 3% of frames, flips 1 to 3 bits in 2%, truncates 1%, duplicates 2%, delays 2% behind the next frame and inserts garbage before 0.5%. These rates are chosen to stress the parser and do not come from any real radio.

### Nominal flight (seed 1, harsh link, fitted parameters)

The simulated vehicle burns for 2.5 s at 60 m/s^2 net acceleration, coasts to a 1334.7 m apogee at t = 23.80 s, free falls 2 s, descends under a parachute at about 8 m/s, and touches down at t = 187.99 s.

| Event | Truth | FSM transition | Latency |
|---|---|---|---|
| Launch | 6.000 s | ARMED to BOOST at 6.115 s | 0.115 s |
| Burnout | 8.500 s | BOOST to COAST at 8.710 s | 0.210 s |
| Apogee | 23.80 s | COAST to DESCENT at 24.315 s | 0.52 s |
| Touchdown | 187.99 s | DESCENT to LANDED at 190.045 s | 2.06 s |

Seeds 2 and 3 are within 0.03 s of these numbers for BOOST, COAST and DESCENT and give LANDED at 190.045 s. The mode sequence ARMED, BOOST, COAST, DESCENT, LANDED came out correctly in all 40 harsh-link flights with seeds 101 to 140, for baseline, oracle and every fitted parameter set.

On the harsh link in seed 1 the sender emitted 25,087 frames (820,164 bytes). The parser delivered 23,187 packets (92.4%) after rejecting 597 CRC failures, 67 bad headers, 454 duplicates and 436 stale packets, with 1,464 sequence gaps left unfilled.

### Estimator accuracy and the tuning step

The filter has five noise parameters. The fit runs Nelder-Mead in log10 space against `flight_sim --eval`, minimising RMSE against simulator truth on 16 training flights, and is then scored on held-out flights. All scoring below uses the same 40 held-out seeds (101 to 140) on the harsh link, which the fit never saw.

- **Baseline** is the untuned default, every sigma set to 1.0.
- **Tuned** is a fitted result. `params/tuned.txt` is the fit on training seeds 1 to 16 (124 objective evaluations).
- **Oracle** is the filter given the simulator's true noise values converted by hand. It is a reference point, not something a real system would have.

Single fit (`python/tune_estimator.py`, pooled RMSE over the 40 flights):

| Held-out, noise x1 | RMSE alt | RMSE vel | Worst alt error | Worst vel error |
|---|---|---|---|---|
| Baseline | 0.401 m | 0.420 m/s | 1.68 m | 2.40 m/s |
| Tuned | 0.208 m | 0.052 m/s | 0.85 m | 1.38 m/s |
| Oracle | 0.206 m | 0.053 m/s | 1.20 m | 1.38 m/s |

At twice the sensor noise, without refitting, baseline was 0.802 m and 0.841 m/s, tuned 0.411 m and 0.093 m/s, and oracle (scaled x2) 0.403 m and 0.090 m/s.

Five independent fits (`python/report_results.py`). Each fit trains on its own 16 seeds (1001 to 1016, 2001 to 2016, up to 5001 to 5016) and is scored on the same 40 held-out flights. "Spread" for fitted rows is the sample standard deviation across the five fits. Per-flight spread is the standard deviation of RMSE across the 40 flights.

| Held-out, noise x1 | Altitude RMSE (m) | Velocity RMSE (m/s) |
|---|---|---|
| Baseline, pooled | 0.401 | 0.421 |
| Baseline, per flight (mean +- sd) | 0.396 +- 0.063 | 0.420 +- 0.017 |
| Oracle, pooled | 0.206 | 0.053 |
| Tuned, pooled, mean +- sd over 5 fits | 0.206 +- 0.002 (range 0.203 to 0.209) | 0.054 +- 0.001 (range 0.052 to 0.056) |
| Tuned, per flight (mean +- sd, all 200 flights) | 0.196 +- 0.065 | 0.051 +- 0.018 |
| Improvement over baseline, per fit | 48.0% to 49.3% | 86.8% to 87.6% |

Worst single-flight errors across the 40 held-out flights were 0.81 to 1.04 m and 1.36 to 1.38 m/s for the five fits, against 1.68 m and 2.40 m/s for the baseline.

The fitted error is stable but the fitted parameters are not. Across the five fits `sigma_accel` was 0.52 +- 0.32, `sigma_bias` 0.0050 +- 0.0054, `sigma_baro` 3.2 +- 1.2, `sigma_gps_alt` 25 +- 19 and `sigma_gps_vel` 0.75 +- 0.23, against oracle values of 0.15, 0.002, 1.2, 3.0 and 0.25. The fit reaches oracle-level error without recovering the true noise values, so the five parameters are only loosely identified by RMSE alone (the fit mostly ignores GPS altitude). Each fit used one starting point, so none is shown to be a global optimum.

The largest velocity error in the fitted runs (about 1.4 m/s) happens right after burnout at t = 8.5 s. I did not investigate it further.

### Stated bounds checked by the tests

| Test | Bound | Measured worst case |
|---|---|---|
| Baseline params, harsh link, seeds 1 to 10 | RMSE < 1.0 m and 1.0 m/s, max < 4 m and 4 m/s | max 1.68 m and 2.40 m/s over seeds 101 to 140 |
| Fitted params (`params/tuned.txt`), harsh link, seeds 201 to 210 (unseen) | RMSE < 0.4 m and 0.15 m/s, max < 2 m and 3 m/s | RMSE 0.208 m and 0.052 m/s, max 0.85 m and 1.38 m/s over seeds 101 to 140 |
| Baseline params, 0.3 s IMU gap in coast, seed 3 | max < 2.5 m and 3 m/s | 1.18 m and 1.58 m/s for seed 3 (seeds 1 to 5: 1.18 to 1.59 m, 1.44 to 1.78 m/s) |

The bounds are roughly twice the measured worst case. They detect regressions, they are not derived from theory.

### Tests, sanitizers and fuzzing

- 67 test cases pass in the Release build and in the ASan + UBSan build. Mutating the FSM hold timer or the duplicate check made the suite fail, so the tests do detect those faults.
- Parser tests cover truncation, CRC corruption, bad length, duplicates, out-of-order, sequence wraparound, sender restart, false sync inside payloads, byte-at-a-time feeding and byte accounting.
- FSM tests cover every forward transition, the disarm path, short-spike rejection, each of PREFLIGHT, ARMED, BOOST, COAST and DESCENT going to SAFE on abort and on each of the three fault types, SAFE latching, guarded reset, and LANDED ignoring faults and aborts.
- End-to-end tests cover the nominal sequence and timing, and a second set of profiles with injected events and exact mode sequences asserted: abort during BOOST (ARMED, BOOST, SAFE with reason abort, at the commanded time), abort on the pad, an abort after landing being ignored, IMU dropout during COAST (ARMED, BOOST, COAST, SAFE with reason imu_timeout, asserted to occur 0.4 to 0.9 s after the dropout starts), baro dropout during COAST, IMU or baro bad values, and a 0.3 s IMU gap that must not cause SAFE.
- Fuzz, ASan + UBSan, `parser_fuzz 100000 1`: 100,000 inputs (42.1 MB) with no crash, sanitizer report or invariant violation. The inputs reached 671,579 delivered packets, 112,344 CRC errors, 247,297 bad headers, 1,676 duplicates, 3,765 stale packets and 240,154 sequence restarts. Checked invariants are bounded buffering, exact byte accounting, round-trip of every delivered packet, and identical output whether the data arrives whole, byte by byte or in 7-byte chunks. A second run, `parser_fuzz 30000 7`, also passed. The parser source did not change after the 100,000-input run.

### A bug the added tests found

The first version of the 0.3 s IMU-gap test failed. While IMU packets were missing, baro and GPS updates were applied to a filter state that had stopped advancing, so the 150 m/s climb produced innovation errors of up to 7.4 m in altitude and 8.2 m/s in velocity. The pipeline now carries the filter forward to each baro or GPS timestamp using the last IMU force before applying the update. With that change the same flights stay under 1.6 m and 1.8 m/s. The fitted parameters were regenerated after the change, and every fitted number in this README is from after it.

## Limitations

- The simulator is one-dimensional vertical motion with no drag, no wind, no attitude and no thrust curve. The barometer model is the same ISA formula the estimator inverts, so there is no model mismatch there. Real accuracy would be worse.
- Calibration assumes the vehicle is stationary for the first two seconds and does not check that it is.
- Baro and GPS measurements are applied after a zero-order-hold carry-forward, so latency in the sensor itself is not compensated.
- Tuning uses simulator truth. On a vehicle you would need a reference trajectory, for example from a better sensor or a recorded flight.
- The corruption model flips at most 3 bits per frame. CRC-16 detects all such errors at these frame lengths, so the end-to-end tests never see a corrupted frame pass the CRC. The fuzz harness covers arbitrary byte patterns separately.
- Fuzzing is the self-contained random harness. The libFuzzer entry point (`-DFT_LIBFUZZER=ON`) has not been built or run.
- CI: the first GitHub Actions run (commit 74768ff, run 42533663296) passed all four jobs: build and test on ubuntu-latest and macos-latest, the ASan + UBSan build with `parser_fuzz 30000 7`, and the tuning re-run. That run only shows the jobs exit successfully. I did not compare its tuning output to the committed numbers.

## What I would do next

These are gaps I know about, not a roadmap I have started.

- Replace the 1-D simulator with one that has drag, a thrust curve, wind and attitude, and check whether the filter and mode thresholds still hold. The barometer model currently matches the estimator exactly, which flatters the accuracy numbers.
- Handle the velocity error just after burnout (about 1.4 m/s), which I have not diagnosed.
- Add a real response to SAFE in flight. Today it only records the fault, and an abort does not change the simulated vehicle.
- Check that the vehicle is stationary during ground calibration instead of assuming it.
- Make the five filter parameters better identified. The five fits agree on error but not on parameter values, so the fit would need a regularised or lower-dimensional search.
- Build and run the libFuzzer target on a clang that ships libFuzzer, and keep a corpus, instead of relying only on the random harness.
- Compare the CI tuning job's output to the committed results and fail when they differ.
- Add a LICENSE file. The repository has none yet.
