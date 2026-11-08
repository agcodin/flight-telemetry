#!/usr/bin/env python3
"""Repeat the noise-parameter fit with several independent training sets and
report mean and spread of the held-out result.

Each replicate fits on its own 16 training seeds, then every method is scored
flight by flight on the same 40 held-out seeds (101..140). Spread is the
standard deviation across the 5 replicates (for the fitted rows) or across the
40 flights (for per-flight variation).
"""
import json
import re
import subprocess
import sys

import numpy as np

import tune_estimator as te

REPLICATES = 5
TRAIN_SIZE = 16
FLIGHT_RE = re.compile(r"FLIGHT seed=(\d+) rmse_alt=([\d.]+) rmse_vel=([\d.]+) max_alt=([\d.]+) max_vel=([\d.]+) sequence_ok=(\d)")


def per_flight(binary, params, seeds, noise=1.0):
    arg = ",".join(f"{k}={params[k]:.6g}" for k in te.KEYS)
    out = subprocess.run([binary, "--eval", str(seeds[0]), str(seeds[1]), "--per-flight", "--noise", str(noise),
                          "--channel", "harsh", "--params", arg], capture_output=True, text=True, check=True).stdout
    rows = [tuple(float(x) for x in m.groups()) for m in FLIGHT_RE.finditer(out)]
    return np.array(rows)  # columns: seed, rmse_alt, rmse_vel, max_alt, max_vel, ok


def fit(binary, train):
    base = te.evaluate(binary, te.NAIVE, train)

    def cost(logp):
        p = {k: float(np.clip(10 ** v, te.LO, te.HI)) for k, v in zip(te.KEYS, logp)}
        r = te.evaluate(binary, p, train)
        return r["rmse_alt"] / base["rmse_alt"] + r["rmse_vel"] / base["rmse_vel"]

    x, _ = te.nelder_mead(cost, np.zeros(len(te.KEYS)))
    return {k: float(np.clip(10 ** v, te.LO, te.HI)) for k, v in zip(te.KEYS, x)}


def main():
    binary = sys.argv[1] if len(sys.argv) > 1 else "build/flight_sim"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "results/multiseed_results.json"
    held = te.HELD_OUT
    naive = per_flight(binary, te.NAIVE, held)
    oracle = per_flight(binary, te.ORACLE_AT_SCALE_1, held)

    fits, tuned_rows = [], []
    for r in range(REPLICATES):
        first = 1000 * (r + 1) + 1
        train = (first, first + TRAIN_SIZE - 1)
        params = fit(binary, train)
        fits.append(dict(train_seeds=train, params=params))
        tuned_rows.append(per_flight(binary, params, held))
        print(f"replicate {r + 1}/{REPLICATES} trained on seeds {train[0]}..{train[1]}", flush=True)

    def pooled(rows, col):  # pooled RMSE over flights, as flight_sim --eval reports it
        return float(np.sqrt(np.mean(rows[:, col] ** 2)))

    summary = {}
    for name, col in (("rmse_alt", 1), ("rmse_vel", 2)):
        reps = np.array([pooled(t, col) for t in tuned_rows])
        flights = np.concatenate([t[:, col] for t in tuned_rows])
        summary[name] = dict(
            baseline_pooled=pooled(naive, col),
            baseline_per_flight_mean=float(naive[:, col].mean()), baseline_per_flight_std=float(naive[:, col].std(ddof=1)),
            oracle_pooled=pooled(oracle, col),
            tuned_pooled_mean=float(reps.mean()), tuned_pooled_std_across_fits=float(reps.std(ddof=1)),
            tuned_pooled_min=float(reps.min()), tuned_pooled_max=float(reps.max()),
            tuned_per_flight_mean=float(flights.mean()), tuned_per_flight_std=float(flights.std(ddof=1)),
            improvement_pct_per_fit=[float(100 * (1 - v / pooled(naive, col))) for v in reps],
        )
    # worst-case errors across flights, per fit
    summary["max_alt_worst_per_fit"] = [float(t[:, 3].max()) for t in tuned_rows]
    summary["max_vel_worst_per_fit"] = [float(t[:, 4].max()) for t in tuned_rows]
    summary["baseline_worst"] = dict(max_alt=float(naive[:, 3].max()), max_vel=float(naive[:, 4].max()))
    summary["sequence_ok_flights"] = dict(baseline=int(naive[:, 5].sum()), oracle=int(oracle[:, 5].sum()),
                                          tuned=[int(t[:, 5].sum()) for t in tuned_rows], per=len(naive))
    summary["fitted_params_mean_std"] = {k: [float(np.mean([f["params"][k] for f in fits])),
                                             float(np.std([f["params"][k] for f in fits], ddof=1))] for k in te.KEYS}
    with open(out_path, "w") as f:
        json.dump(dict(held_out_seeds=held, replicates=REPLICATES, fits=fits, summary=summary), f, indent=2)

    for name in ("rmse_alt", "rmse_vel"):
        s = summary[name]
        unit = "m" if name == "rmse_alt" else "m/s"
        print(f"\n{name} ({unit}), {len(naive)} held-out flights")
        print(f"  baseline  pooled {s['baseline_pooled']:.3f}   per-flight mean {s['baseline_per_flight_mean']:.3f} +- {s['baseline_per_flight_std']:.3f}")
        print(f"  oracle    pooled {s['oracle_pooled']:.3f}")
        print(f"  tuned     pooled mean {s['tuned_pooled_mean']:.3f} +- {s['tuned_pooled_std_across_fits']:.3f} across {REPLICATES} fits "
              f"(range {s['tuned_pooled_min']:.3f}..{s['tuned_pooled_max']:.3f}); per-flight mean {s['tuned_per_flight_mean']:.3f} +- {s['tuned_per_flight_std']:.3f}")
        print("  improvement per fit %: " + ", ".join(f"{v:.1f}" for v in s["improvement_pct_per_fit"]))
    print("\nworst max_alt per fit:", [round(v, 2) for v in summary["max_alt_worst_per_fit"]], " baseline", round(summary["baseline_worst"]["max_alt"], 2))
    print("worst max_vel per fit:", [round(v, 2) for v in summary["max_vel_worst_per_fit"]], " baseline", round(summary["baseline_worst"]["max_vel"], 2))
    print("sequence ok:", summary["sequence_ok_flights"])
    for k, (m, s) in summary["fitted_params_mean_std"].items():
        print(f"  {k:14s} {m:.4f} +- {s:.4f}")


if __name__ == "__main__":
    main()
