#!/usr/bin/env python3
"""Fit the Kalman filter's five noise parameters from simulated flights.

The C++ `flight_sim --eval` mode runs full flights (sensor sim -> lossy channel
-> parser -> estimator -> FSM) and reports RMSE against simulator truth. This
script minimises that RMSE with a Nelder-Mead search in log space, using only
training seeds, then scores the result on separate held-out seeds.

Supervised by design: it uses simulator ground truth, which a real vehicle
would not have. On hardware the same search would need a reference trajectory.

Usage: python3 python/tune_estimator.py [--bin build/flight_sim] [--out params/tuned.txt]
"""
import argparse
import json
import re
import subprocess
import sys

import numpy as np

KEYS = ["sigma_accel", "sigma_bias", "sigma_baro", "sigma_gps_alt", "sigma_gps_vel"]
NAIVE = dict.fromkeys(KEYS, 1.0)
# Values copied by hand from the simulator's noise config (include/ft/sim.hpp,
# NoiseConfig). sigma_baro is 12 Pa converted at ~10 Pa/m. "Oracle" means the
# filter was told the true sensor noise, which is a reference, not a fitted value.
ORACLE_AT_SCALE_1 = dict(sigma_accel=0.15, sigma_bias=0.002, sigma_baro=1.2,
                         sigma_gps_alt=3.0, sigma_gps_vel=0.25)

TRAIN = (1, 16)
HELD_OUT = (101, 140)
LO, HI = 1e-4, 1e2

EVAL_RE = re.compile(r"EVAL flights=(\d+) sequence_ok=(\d+) rmse_alt=([\d.]+) rmse_vel=([\d.]+) "
                     r"max_alt=([\d.]+) max_vel=([\d.]+)")


def evaluate(binary, params, seeds, noise=1.0, channel="harsh"):
    arg = ",".join(f"{k}={params[k]:.6g}" for k in KEYS)
    out = subprocess.run([binary, "--eval", str(seeds[0]), str(seeds[1]), "--noise", str(noise),
                          "--channel", channel, "--params", arg],
                         capture_output=True, text=True, check=True).stdout
    m = EVAL_RE.search(out)
    if not m:
        sys.exit(f"could not parse flight_sim output: {out!r}")
    n, ok, ra, rv, ma, mv = m.groups()
    return dict(flights=int(n), sequence_ok=int(ok), rmse_alt=float(ra), rmse_vel=float(rv),
                max_alt=float(ma), max_vel=float(mv))


def nelder_mead(f, x0, step=0.5, iters=300):
    n = len(x0)
    pts = [np.array(x0, float)]
    for i in range(n):
        p = np.array(x0, float)
        p[i] += step
        pts.append(p)
    vals = [f(p) for p in pts]
    for _ in range(iters):
        order = np.argsort(vals)
        pts = [pts[i] for i in order]
        vals = [vals[i] for i in order]
        if abs(vals[-1] - vals[0]) < 1e-5 * max(1.0, abs(vals[0])):
            break
        c = np.mean(pts[:-1], axis=0)
        xr = c + (c - pts[-1])
        fr = f(xr)
        if fr < vals[0]:
            xe = c + 2 * (c - pts[-1])
            fe = f(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = c + 0.5 * ((pts[-1] if fr >= vals[-1] else xr) - c)
            fc = f(xc)
            if fc < min(fr, vals[-1]):
                pts[-1], vals[-1] = xc, fc
            else:
                for i in range(1, n + 1):
                    pts[i] = pts[0] + 0.5 * (pts[i] - pts[0])
                    vals[i] = f(pts[i])
    best = int(np.argmin(vals))
    return pts[best], vals[best]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bin", default="build/flight_sim")
    ap.add_argument("--out", default="params/tuned.txt")
    ap.add_argument("--results", default="results/tuning_results.json")
    a = ap.parse_args()

    base_train = evaluate(a.bin, NAIVE, TRAIN)
    n_evals = [0]

    def cost(logp):
        n_evals[0] += 1
        p = {k: float(np.clip(10 ** v, LO, HI)) for k, v in zip(KEYS, logp)}
        r = evaluate(a.bin, p, TRAIN)
        # Normalised by the baseline so metres and m/s count equally.
        return r["rmse_alt"] / base_train["rmse_alt"] + r["rmse_vel"] / base_train["rmse_vel"]

    x, c = nelder_mead(cost, np.zeros(len(KEYS)))
    tuned = {k: float(np.clip(10 ** v, LO, HI)) for k, v in zip(KEYS, x)}
    print(f"search finished: {n_evals[0]} objective evaluations over seeds {TRAIN}, final cost {c:.4f}")

    rows = {}
    for label, noise in (("held_out_same_noise", 1.0), ("held_out_double_noise", 2.0)):
        oracle = {k: v * noise for k, v in ORACLE_AT_SCALE_1.items()}
        rows[label] = dict(
            noise_scale=noise,
            baseline=evaluate(a.bin, NAIVE, HELD_OUT, noise),
            tuned=evaluate(a.bin, tuned, HELD_OUT, noise),
            oracle=evaluate(a.bin, oracle, HELD_OUT, noise),
        )
    rows["train"] = dict(noise_scale=1.0, baseline=base_train, tuned=evaluate(a.bin, tuned, TRAIN))

    with open(a.out, "w") as f:
        f.write("# Fitted by python/tune_estimator.py on simulated flights, seeds %d..%d\n" % TRAIN)
        for k in KEYS:
            f.write(f"{k}={tuned[k]:.6g}\n")
    with open(a.results, "w") as f:
        json.dump(dict(train_seeds=TRAIN, held_out_seeds=HELD_OUT, evaluations=n_evals[0],
                       naive=NAIVE, tuned=tuned, oracle_noise1=ORACLE_AT_SCALE_1, results=rows), f, indent=2)

    print("\nparameters:")
    for k in KEYS:
        print(f"  {k:14s} naive {NAIVE[k]:7.3f}   tuned {tuned[k]:8.4f}   oracle(noise 1) {ORACLE_AT_SCALE_1[k]:7.3f}")
    for label, r in rows.items():
        print(f"\n{label} (noise x{r['noise_scale']}):")
        for name in ("baseline", "tuned", "oracle"):
            if name in r:
                e = r[name]
                print(f"  {name:9s} rmse_alt {e['rmse_alt']:.3f} m  rmse_vel {e['rmse_vel']:.3f} m/s  "
                      f"max_alt {e['max_alt']:.2f}  max_vel {e['max_vel']:.2f}  sequence_ok {e['sequence_ok']}/{e['flights']}")


if __name__ == "__main__":
    main()
