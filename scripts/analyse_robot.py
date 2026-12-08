#!/usr/bin/env python3
"""
analyse_robot.py -- turn bench CSVs, ESP32 serial logs and Pixhawk DataFlash
logs into one locked metrics table and IEEE-ready vector figures.

Nothing in here invents or fills in data. A section whose inputs are empty is
skipped and reported as "NOT MEASURED"; it never falls back to a default.

Usage
    python scripts/analyse_robot.py                       # defaults below
    python scripts/analyse_robot.py --tests hardware/tests \
        --logs hardware/tests/logs --serial hardware/tests/serial \
        --out results

Inputs (all optional, all under --tests unless stated)
    mass_budget.csv, cg_balance.csv, static_thrust.csv, ground_runs_3m.csv,
    ground_energy.csv, rack_calibration.csv, pick_place_trials.csv,
    mode_transition.csv, flights_index.csv
    --logs   folder of Pixhawk DataFlash .bin (or text .log) files, listed
             by file name in flights_index.csv
    --serial folder of CSV files captured by scripts/capture_serial.py from
             the 50 Hz logger in firmware/hybridbot

Outputs (in --out)
    metrics_table.csv       one row per metric: value, SD, CI, n, unit, source
    metrics_table.tex       IEEEtran-ready table (booktabs-free, plain tabular)
    metrics_manifest.json   SHA-256 of every input file + script version, so
                            a number in the paper can be traced to its data
    fig_*.pdf               vector figures, 3.5 in single-column width

Requires: numpy pandas matplotlib scipy pymavlink   (see scripts/requirements.txt)
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy import stats

SCRIPT_VERSION = "1.0.0"
G = 9.80665

# ----------------------------------------------------------------- figure style
IEEE_COL_IN = 3.5
plt.rcParams.update({
    "font.family": "serif",
    "font.serif": ["Times New Roman", "Times", "DejaVu Serif"],
    "font.size": 8, "axes.labelsize": 8, "axes.titlesize": 8,
    "legend.fontsize": 7, "xtick.labelsize": 7, "ytick.labelsize": 7,
    "axes.linewidth": 0.6, "lines.linewidth": 1.0,
    "pdf.fonttype": 42, "ps.fonttype": 42,          # embedded TrueType: IEEE PDF eXpress
    "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
})


def fig(h=2.2):
    return plt.subplots(figsize=(IEEE_COL_IN, h))


# --------------------------------------------------------------------- helpers
class Metrics:
    def __init__(self):
        self.rows = []
        self.missing = []

    def add(self, group, name, value, unit, n, sd=None, ci=None, source="", note=""):
        self.rows.append(dict(group=group, metric=name, value=value, sd=sd,
                              ci_low=None if ci is None else ci[0],
                              ci_high=None if ci is None else ci[1],
                              n=n, unit=unit, source=source, note=note))

    def skip(self, group, why):
        self.missing.append((group, why))
        print(f"  [skip] {group}: {why}")


def _trapz(y, x):
    f = getattr(np, "trapezoid", None) or getattr(np, "trapz")
    return f(y, x)


def mean_sd_ci(x):
    """Mean, sample SD and two-sided 95 % t-interval for the mean."""
    x = np.asarray(pd.to_numeric(pd.Series(x), errors="coerce").dropna(), float)
    n = len(x)
    if n == 0:
        return None, None, None, 0
    m = float(np.mean(x))
    if n == 1:
        return m, None, None, 1
    sd = float(np.std(x, ddof=1))
    h = stats.t.ppf(0.975, n - 1) * sd / math.sqrt(n)
    return m, sd, (m - h, m + h), n


def wilson(k, n, z=1.959964):
    """Wilson score 95 % interval for a binomial proportion."""
    if n == 0:
        return None, None
    p = k / n
    den = 1 + z * z / n
    c = (p + z * z / (2 * n)) / den
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / den
    return max(0.0, c - h), min(1.0, c + h)


def read_csv(path: Path):
    if not path.exists():
        return None
    df = pd.read_csv(path, comment="#")
    df.columns = [c.strip() for c in df.columns]
    return df


def num(df, col):
    return pd.to_numeric(df[col], errors="coerce") if col in df else pd.Series(dtype=float)


def sha256(p: Path):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


# ===================================================================== MASS & CG
def do_mass(T, M):
    df = read_csv(T / "mass_budget.csv")
    if df is None:
        return M.skip("mass", "mass_budget.csv not found")
    reps = df[[c for c in ("m1_g", "m2_g", "m3_g") if c in df]].apply(pd.to_numeric, errors="coerce")
    df["mean_g"] = reps.mean(axis=1)
    for state in ("ALL_UP_arm_retracted", "ALL_UP_arm_extended"):
        r = df[df["item"] == state]
        if len(r) and reps.loc[r.index].notna().any(axis=None):
            m, sd, ci, n = mean_sd_ci(reps.loc[r.index[0]].values)
            M.add("Mass", f"All-up mass ({state.split('_')[-1]})", m, "g", n, sd, ci, "mass_budget.csv")
    parts = df[(df["subsystem"] != "total") & df["mean_g"].notna()]
    if len(parts):
        total_parts = float(parts["mean_g"].sum())
        M.add("Mass", "Sum of weighed components", total_parts, "g", len(parts),
              source="mass_budget.csv", note="each row = all qty weighed together")
        for sub, g in parts.groupby("subsystem")["mean_g"].sum().items():
            M.add("Mass", f"Subsystem mass: {sub}", float(g), "g", int((parts["subsystem"] == sub).sum()),
                  source="mass_budget.csv")
    if not len(parts) and not any(r["group"] == "Mass" for r in M.rows):
        M.skip("mass", "no weights entered")

    cg = read_csv(T / "cg_balance.csv")
    if cg is not None and num(cg, "cg_offset_mm_fwd_of_rotor_centre").notna().any():
        out = {}
        for st, g in cg.groupby("arm_state"):
            m, sd, ci, n = mean_sd_ci(num(g, "cg_offset_mm_fwd_of_rotor_centre"))
            if n:
                out[st] = m
                M.add("Mass", f"CG offset fwd of rotor centre ({st})", m, "mm", n, sd, ci, "cg_balance.csv")
        if len(out) == 2:
            M.add("Mass", "CG shift, arm retracted -> extended",
                  out.get("extended_40", np.nan) - out.get("retracted_180", np.nan), "mm", None,
                  source="cg_balance.csv")
    else:
        M.skip("cg", "cg_balance.csv empty")


def all_up_mass_g(M):
    for r in M.rows:
        if r["metric"].startswith("All-up mass (retracted)") and r["value"] is not None:
            return r["value"]
    return None


# ================================================================ STATIC THRUST
def do_thrust(T, M, out):
    df = read_csv(T / "static_thrust.csv")
    if df is None or not num(df, "thrust_g").notna().any():
        return M.skip("thrust", "static_thrust.csv empty")
    df["thrust_g"] = num(df, "thrust_g")
    df["current_A"] = num(df, "current_A")
    df["throttle_pct"] = num(df, "throttle_pct")
    full = df[df["throttle_pct"] == 100]

    singles = full[full["motor_id"].isin(["M1", "M2", "M3", "M4"])]
    per_motor = singles.groupby("motor_id")["thrust_g"].mean().dropna()
    for mid, g in singles.groupby("motor_id"):
        m, sd, ci, n = mean_sd_ci(g["thrust_g"])
        if n:
            M.add("Thrust", f"Static thrust {mid} @100%", m, "g", n, sd, ci, "static_thrust.csv")
    allm = full[full["motor_id"] == "ALL"]
    total, total_sd, total_n, how = None, None, 0, ""
    if allm["thrust_g"].notna().any():
        total, total_sd, ci, total_n = mean_sd_ci(allm["thrust_g"])
        how = "all four together"
        M.add("Thrust", "Total static thrust @100% (measured together)", total, "g", total_n, total_sd, ci,
              "static_thrust.csv")
    elif len(per_motor) == 4:
        total = float(per_motor.sum())
        how = "sum of four single-motor means"
        M.add("Thrust", "Total static thrust @100% (sum of motors)", total, "g", 4,
              source="static_thrust.csv", note="sum of means; no interaction effects")
    mass = all_up_mass_g(M)
    if total and mass:
        M.add("Thrust", "Thrust-to-weight ratio", total / mass, ":1", total_n or 4,
              source="static_thrust.csv + mass_budget.csv", note=how)
    if full["current_A"].notna().any():
        m, sd, ci, n = mean_sd_ci(full.loc[full["motor_id"] != "ALL", "current_A"])
        if n:
            M.add("Thrust", "Per-motor current @100%", m, "A", n, sd, ci, "static_thrust.csv",
                  note="compare with A2212/13T rating")
    if "motor_case_temp_C_after_30s" in df:
        m, sd, ci, n = mean_sd_ci(df.loc[df["throttle_pct"] == 100, "motor_case_temp_C_after_30s"])
        if n:
            M.add("Thrust", "Motor case temp after 30 s @100%", m, "degC", n, sd, ci, "static_thrust.csv")

    f, ax = fig()
    for mid, g in df[df["motor_id"] != "ALL"].groupby("motor_id"):
        s = g.groupby("throttle_pct")["thrust_g"].agg(["mean", "std"]).dropna(subset=["mean"])
        if len(s):
            ax.errorbar(s.index, s["mean"], yerr=s["std"].fillna(0), marker="o", ms=3, capsize=2, label=mid)
    if mass:
        ax.axhline(mass / 4, ls="--", lw=0.8, c="k", label="hover share (mass/4)")
        ax.axhline(mass / 2, ls=":", lw=0.8, c="k", label="2:1 share (mass/2)")
    ax.set_xlabel("Throttle (%)"); ax.set_ylabel("Static thrust (g)")
    ax.legend(frameon=False, ncol=2); ax.grid(alpha=0.3, lw=0.4)
    f.savefig(out / "fig_thrust_curve.pdf"); plt.close(f)


# ================================================================== GROUND RUNS
def do_ground(T, M, out, energy_store):
    df = read_csv(T / "ground_runs_3m.csv")
    if df is not None and num(df, "time_s").notna().any():
        v = num(df, "distance_m") / num(df, "time_s")
        m, sd, ci, n = mean_sd_ci(v)
        M.add("Ground", "Ground speed (3 m runs)", m, "m/s", n, sd, ci, "ground_runs_3m.csv")
        m, sd, ci, n = mean_sd_ci(num(df, "lateral_drift_cm").abs())
        if n:
            M.add("Ground", "|Lateral drift| over 3 m", m, "cm", n, sd, ci, "ground_runs_3m.csv",
                  note="open loop, no encoders")
    else:
        M.skip("ground speed", "ground_runs_3m.csv empty")

    ge = read_csv(T / "ground_energy.csv")
    if ge is None:
        return M.skip("ground energy", "ground_energy.csv not found")
    e_wh = num(ge, "energy_Wh")
    alt = num(ge, "mAh_used") / 1000 * num(ge, "avg_V")
    e_j = e_wh.fillna(alt) * 3600
    d = num(ge, "distance_m")
    jpm = (e_j / d).dropna()
    if len(jpm):
        m, sd, ci, n = mean_sd_ci(jpm)
        energy_store["ground"] = jpm.values
        M.add("Energy", "Ground cost of transport", m, "J/m", n, sd, ci, "ground_energy.csv",
              note="pack-side energy incl. LM2596 + L298N losses")
        p = (e_j / num(ge, "duration_s")).dropna()
        m, sd, ci, n = mean_sd_ci(p)
        if n:
            M.add("Energy", "Ground driving power", m, "W", n, sd, ci, "ground_energy.csv")
    else:
        M.skip("ground energy", "ground_energy.csv has no energy+distance rows")


# ============================================================ RACK CALIBRATION
def do_rack(T, M, out):
    df = read_csv(T / "rack_calibration.csv")
    if df is None or not num(df, "displacement_mm_from_retracted").notna().any():
        return M.skip("rack", "rack_calibration.csv empty")
    df["x"] = num(df, "cmd_deg"); df["y"] = num(df, "displacement_mm_from_retracted")
    d = df.dropna(subset=["x", "y"])
    fit = stats.linregress(d["x"], d["y"])
    resid = d["y"] - (fit.intercept + fit.slope * d["x"])
    M.add("Manipulator", "Rack gain (fit slope)", fit.slope, "mm/deg", len(d), fit.stderr, None,
          "rack_calibration.csv", note="SD column = standard error of slope")
    M.add("Manipulator", "Rack calibration R^2", fit.rvalue ** 2, "-", len(d), source="rack_calibration.csv")
    M.add("Manipulator", "Rack residual RMS", float(np.sqrt(np.mean(resid ** 2))), "mm", len(d),
          source="rack_calibration.csv")
    stroke = d.groupby("x")["y"].mean()
    if 40 in stroke and 180 in stroke:
        M.add("Manipulator", "Rack stroke (40 deg vs 180 deg)", float(stroke[40] - stroke[180]), "mm",
              int((d["x"].isin([40, 180])).sum()), source="rack_calibration.csv")
    rep = d.groupby(["x", "approach"])["y"].std(ddof=1).dropna()
    if len(rep):
        M.add("Manipulator", "Repeatability (pooled SD per angle/approach)",
              float(np.sqrt(np.mean(rep ** 2))), "mm", len(d), source="rack_calibration.csv")
    if "approach" in d and d["approach"].nunique() == 2:
        piv = d.groupby(["x", "approach"])["y"].mean().unstack()
        if piv.shape[1] == 2:
            hyst = (piv.iloc[:, 0] - piv.iloc[:, 1]).abs().max()
            M.add("Manipulator", "Max hysteresis between approach directions", float(hyst), "mm",
                  len(piv), source="rack_calibration.csv")

    f, ax = fig()
    for ap, g in d.groupby("approach"):
        ax.plot(g["x"], g["y"], "o" if "retracted" in str(ap) else "s", ms=3, mfc="none", label=str(ap))
    xs = np.linspace(d["x"].min(), d["x"].max(), 50)
    ax.plot(xs, fit.intercept + fit.slope * xs, "k-", lw=0.8,
            label=f"fit: {fit.slope:.3f} mm/deg, $R^2$={fit.rvalue**2:.3f}")
    ax.set_xlabel("Commanded servo angle (deg)"); ax.set_ylabel("Rack displacement (mm)")
    ax.invert_xaxis(); ax.legend(frameon=False); ax.grid(alpha=0.3, lw=0.4)
    f.savefig(out / "fig_rack_calibration.pdf"); plt.close(f)


# ================================================================ PICK & PLACE
def do_pick(T, M, out):
    df = read_csv(T / "pick_place_trials.csv")
    if df is None or not num(df, "pick_success").notna().any():
        return M.skip("pick-and-place", "pick_place_trials.csv empty")
    df["pick"] = num(df, "pick_success"); df["place"] = num(df, "place_success")
    done = df.dropna(subset=["pick"])
    k, n = int(done["pick"].sum()), len(done)
    M.add("Pick-and-place", "Pick success rate", k / n, "fraction", n, ci=wilson(k, n),
          source="pick_place_trials.csv", note="95% Wilson interval")
    pl = done.dropna(subset=["place"])
    if len(pl):
        k2, n2 = int(pl["place"].sum()), len(pl)
        M.add("Pick-and-place", "Place success rate (end-to-end)", k2 / n2, "fraction", n2, ci=wilson(k2, n2),
              source="pick_place_trials.csv", note="95% Wilson interval")
    ex, ey = num(done, "place_err_x_mm"), num(done, "place_err_y_mm")
    e = np.sqrt(ex ** 2 + ey ** 2).dropna()
    if len(e):
        m, sd, ci, nn = mean_sd_ci(e)
        M.add("Pick-and-place", "Placement error (radial)", m, "mm", nn, sd, ci, "pick_place_trials.csv")
    m, sd, ci, nn = mean_sd_ci(num(done, "cycle_time_s"))
    if nn:
        M.add("Pick-and-place", "Cycle time", m, "s", nn, sd, ci, "pick_place_trials.csv")
    if "servo_rail_min_V" in done and num(done, "servo_rail_min_V").notna().any():
        M.add("Pick-and-place", "Lowest servo-rail voltage seen", float(num(done, "servo_rail_min_V").min()),
              "V", int(num(done, "servo_rail_min_V").notna().sum()), source="pick_place_trials.csv")

    cats, rates, lo, hi, ns = [], [], [], [], []
    for c, g in done.groupby("cargo_type"):
        kk, nn = int(g["pick"].sum()), len(g)
        a, b = wilson(kk, nn)
        cats.append(str(c)); rates.append(kk / nn); lo.append(kk / nn - a); hi.append(b - kk / nn); ns.append(nn)
        M.add("Pick-and-place", f"Pick success, cargo {c}", kk / nn, "fraction", nn, ci=(a, b),
              source="pick_place_trials.csv")
    f, ax = fig(2.0)
    ax.bar(cats, rates, yerr=[lo, hi], capsize=3, color="0.6", edgecolor="k", lw=0.5)
    for i, nn in enumerate(ns):
        ax.text(i, 0.03, f"n={nn}", ha="center", fontsize=6)
    ax.set_ylim(0, 1.05); ax.set_xlabel("Cargo type"); ax.set_ylabel("Pick success rate")
    ax.grid(axis="y", alpha=0.3, lw=0.4)
    f.savefig(out / "fig_pick_place.pdf"); plt.close(f)


# ============================================================ MODE TRANSITION
def do_transition(T, M):
    df = read_csv(T / "mode_transition.csv")
    if df is None or not num(df, "t_end_s").notna().any():
        return M.skip("mode transition", "mode_transition.csv empty")
    df["dur"] = num(df, "t_end_s") - num(df, "t_start_s")
    for tr, g in df.groupby("transition"):
        m, sd, ci, n = mean_sd_ci(g["dur"])
        if n:
            M.add("Mode transition", f"Transition time {tr}", m, "s", n, sd, ci, "mode_transition.csv",
                  note="operator-in-the-loop; includes control-device switch")


# ============================================================ ESP32 SERIAL LOG
SER_COLS = ["t_ms", "mode", "thr", "str", "dutyL", "dutyR", "rack_cmd", "grip_cmd", "quiet_ms"]


def load_serial(folder: Path):
    frames = []
    for p in sorted(folder.glob("*.csv")):
        rows = []
        with open(p, errors="ignore") as f:
            for line in f:
                parts = line.strip().split(",")
                if len(parts) != len(SER_COLS):
                    continue
                try:
                    rows.append([int(x) for x in parts])
                except ValueError:
                    continue            # header or debug line
        if rows:
            d = pd.DataFrame(rows, columns=SER_COLS)
            d["file"] = p.name
            frames.append(d)
    return pd.concat(frames, ignore_index=True) if frames else None


def do_serial(S, M, out, failsafe_ms=400):
    if S is None or not S.exists():
        return M.skip("link/failsafe", "no serial folder")
    d = load_serial(S)
    if d is None or not len(d):
        return M.skip("link/failsafe", "no logger lines found")
    files = d["file"].unique()

    # 1. Link gap while connected and streaming (quiet below the failsafe).
    q = d.loc[d["quiet_ms"] < failsafe_ms, "quiet_ms"]
    M.add("Link", "Browser packet gap, median", float(np.median(q)), "ms", len(q),
          source="serial logs", note="UI streams at 20 Hz; 50 Hz sampling, so +/-20 ms resolution")
    M.add("Link", "Browser packet gap, 99th percentile", float(np.percentile(q, 99)), "ms", len(q),
          source="serial logs")
    M.add("Link", "Samples with gap > 100 ms", float((q > 100).mean()), "fraction", len(q), source="serial logs")

    # 2. End-to-end command latency (phone -> wheel) is NOT measurable from this
    #    log: thr and duty are sampled in the same 20 ms tick. Measure it with
    #    slow-motion video (see BENCH_CHECKLIST.md) and enter it by hand.

    # 3. Failsafe events: quiet_ms crosses the threshold while wheels are driven.
    trip, stop = [], []
    events = []
    for fname, g in d.groupby("file"):
        g = g.reset_index(drop=True)
        cross = g.index[(g["quiet_ms"].shift(1, fill_value=0) < failsafe_ms) & (g["quiet_ms"] >= failsafe_ms)]
        for i in cross:
            if i == 0 or (g.at[i - 1, "dutyL"] == 0 and g.at[i - 1, "dutyR"] == 0):
                continue                                   # wheels were already stopped
            t_last_pkt = g.at[i, "t_ms"] - g.at[i, "quiet_ms"]
            after = g.loc[i:]
            zero = after[(after["dutyL"] == 0) & (after["dutyR"] == 0)]
            if len(zero):
                trip.append(g.at[i, "t_ms"] - t_last_pkt)
                stop.append(zero["t_ms"].iloc[0] - t_last_pkt)
                events.append((fname, i, t_last_pkt))
    if stop:
        m, sd, ci, n = mean_sd_ci(stop)
        M.add("Failsafe", "Link loss -> both duties at zero", m, "ms", n, sd, ci, "serial logs",
              note=f"{failsafe_ms} ms timeout + slew-limited ramp-down (12 counts/20 ms)")
    else:
        M.skip("failsafe", "no link-loss events with wheels driven found in serial logs")

    f, ax = fig()
    xs = np.sort(q.values)
    ax.plot(xs, np.arange(1, len(xs) + 1) / len(xs), "k-")
    ax.axvline(failsafe_ms, ls="--", c="0.4", lw=0.8, label=f"failsafe {failsafe_ms} ms")
    ax.set_xlabel("Time since last browser packet (ms)"); ax.set_ylabel("Empirical CDF")
    ax.set_xscale("symlog", linthresh=50); ax.legend(frameon=False); ax.grid(alpha=0.3, lw=0.4)
    f.savefig(out / "fig_link_gap_cdf.pdf"); plt.close(f)

    if events:
        fname, i, t0 = events[0]
        g = d[d["file"] == fname].reset_index(drop=True)
        w = g[(g["t_ms"] >= t0 - 500) & (g["t_ms"] <= t0 + 1500)]
        f, ax = fig()
        ax.plot(w["t_ms"] - t0, w["dutyL"], label="duty L")
        ax.plot(w["t_ms"] - t0, w["dutyR"], "--", label="duty R")
        ax2 = ax.twinx()
        ax2.plot(w["t_ms"] - t0, w["quiet_ms"], c="0.5", lw=0.8, label="link gap")
        ax2.axhline(failsafe_ms, ls=":", c="0.5", lw=0.8)
        ax.set_xlabel("Time from last browser packet (ms)"); ax.set_ylabel("Applied duty (counts)")
        ax2.set_ylabel("Link gap (ms)")
        ax.legend(frameon=False, loc="upper right"); ax.grid(alpha=0.3, lw=0.4)
        f.savefig(out / "fig_failsafe_event.pdf"); plt.close(f)


# ============================================================ DATAFLASH LOGS
WANT = ["ATT", "CTUN", "BAT", "BAT2", "MODE", "VIBE", "GPS", "CURR"]


def load_dataflash(path: Path):
    from pymavlink import mavutil
    mlog = mavutil.mavlink_connection(str(path))
    data = {k: [] for k in WANT}
    modes = []
    while True:
        m = mlog.recv_match(type=WANT)
        if m is None:
            break
        t = m.get_type()
        d = m.to_dict()
        if "TimeUS" not in d:
            continue
        d["t"] = d["TimeUS"] / 1e6
        if t == "MODE":
            modes.append((d["t"], int(d.get("ModeNum", d.get("Mode", -1)))))
        else:
            data[t].append(d)
    dfs = {k: pd.DataFrame(v) for k, v in data.items() if v}
    t0 = min(df["t"].min() for df in dfs.values()) if dfs else 0.0
    for df in dfs.values():
        df["t"] -= t0
    modes = [(t - t0, mnum) for t, mnum in modes]
    return dfs, modes


def mode_at(modes, t):
    cur = -1
    for tm, mn in modes:
        if tm <= t:
            cur = mn
    return cur


def auto_window(ctun, min_alt=0.5, trim=3.0):
    """Longest contiguous segment above min_alt (relative altitude), trimmed."""
    if ctun is None or "Alt" not in ctun:
        return None
    up = (ctun["Alt"] > min_alt).values
    best, start = (0, 0), None
    for i, u in enumerate(np.append(up, False)):
        if u and start is None:
            start = i
        elif not u and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    if best[1] - best[0] < 2:
        return None
    a, b = ctun["t"].iloc[best[0]] + trim, ctun["t"].iloc[best[1] - 1] - trim
    return (a, b) if b > a else None


def power_series(dfs):
    bat = dfs.get("BAT")
    if bat is None:
        bat = dfs.get("CURR")
    if bat is None or "Volt" not in bat or "Curr" not in bat:
        return None
    if "Instance" in bat:
        bat = bat[bat["Instance"] == bat["Instance"].min()]
    return bat[["t", "Volt", "Curr"]].assign(P=bat["Volt"] * bat["Curr"])


def do_flights(T, L, M, out, energy_store):
    idx = read_csv(T / "flights_index.csv")
    if idx is None or not len(idx):
        return M.skip("flight", "flights_index.csv empty -- list each .bin there")
    if L is None or not L.exists():
        return M.skip("flight", f"log folder {L} missing")
    per = []
    rep = None
    for _, r in idx.iterrows():
        p = L / str(r["log_file"])
        if not p.exists():
            print(f"  [warn] {p} listed but not found"); continue
        print(f"  reading {p.name} ...")
        dfs, modes = load_dataflash(p)
        ctun, att = dfs.get("CTUN"), dfs.get("ATT")
        ws, we = pd.to_numeric(r.get("window_start_s"), errors="coerce"), pd.to_numeric(r.get("window_end_s"), errors="coerce")
        win = (ws, we) if not (np.isnan(ws) or np.isnan(we)) else auto_window(ctun)
        if win is None:
            print(f"  [warn] {p.name}: no airborne window found"); continue
        rec = dict(file=p.name, purpose=str(r.get("purpose", "")), arm=str(r.get("arm_state", "")),
                   location=str(r.get("location", "")), dur=win[1] - win[0], win=win)
        if att is not None:
            a = att[(att["t"] >= win[0]) & (att["t"] <= win[1])]
            if len(a):
                rec["roll_rms"] = float(np.sqrt(np.mean((a["DesRoll"] - a["Roll"]) ** 2)))
                rec["pitch_rms"] = float(np.sqrt(np.mean((a["DesPitch"] - a["Pitch"]) ** 2)))
        if ctun is not None and {"Alt", "DAlt"} <= set(ctun):
            c = ctun[(ctun["t"] >= win[0]) & (ctun["t"] <= win[1])]
            c = c[[mode_at(modes, t) == 2 for t in c["t"]]]            # ALT_HOLD only
            if len(c) > 10:
                rec["alt_rms"] = float(np.sqrt(np.mean((c["Alt"] - c["DAlt"]) ** 2)))
        vib = dfs.get("VIBE")
        if vib is not None:
            v = vib[(vib["t"] >= win[0]) & (vib["t"] <= win[1])]
            if len(v):
                rec["vibe_max"] = float(v[["VibeX", "VibeY", "VibeZ"]].mean().max())
        ps = power_series(dfs)
        if ps is not None:
            pw = ps[(ps["t"] >= win[0]) & (ps["t"] <= win[1])]
            if len(pw) > 2:
                rec["P"] = float(pw["P"].mean()); rec["I"] = float(pw["Curr"].mean())
                rec["E"] = float(_trapz(pw["P"].values, pw["t"].values))
                pm_ok = str(r.get("pm_measures_esc_current", "")).strip().lower() in ("1", "yes", "true", "y")
                if rec["I"] < 3.0 or not pm_ok:
                    rec["P_flag"] = ("current < 3 A in flight: power module is NOT in the ESC path"
                                     if rec["I"] < 3.0 else "pm_measures_esc_current not confirmed in flights_index")
                d_m = pd.to_numeric(r.get("traverse_distance_m"), errors="coerce")
                if "traverse" in rec["purpose"] and d_m and not np.isnan(d_m) and d_m > 0:
                    rec["Jpm"] = rec["E"] / d_m
        per.append(rec)
        if rep is None and "hover" in rec["purpose"] and att is not None:
            rep = (p.name, att, ctun, modes, win)

    if not per:
        return M.skip("flight", "no usable logs")
    F = pd.DataFrame(per)
    M.add("Flight", "Logged flights analysed", len(F), "count", len(F), source="DataFlash")
    m, sd, ci, n = mean_sd_ci(F["dur"])
    M.add("Flight", "Airborne window per flight", m, "s", n, sd, ci, "DataFlash")
    hov = F[F["purpose"].str.contains("hover", na=False)]
    for col, name, unit in (("roll_rms", "Roll tracking error, RMS", "deg"),
                            ("pitch_rms", "Pitch tracking error, RMS", "deg"),
                            ("alt_rms", "ALT_HOLD altitude error, RMS", "m"),
                            ("vibe_max", "Worst-axis mean vibration", "m/s^2")):
        if col in hov and hov[col].notna().any():
            m, sd, ci, n = mean_sd_ci(hov[col])
            M.add("Flight", f"{name} (hover)", m, unit, n, sd, ci, "DataFlash",
                  note="per-flight value, then mean across flights")
    # Power/energy only from flights whose current sensor sees the ESC current.
    if "P_flag" not in F:
        F["P_flag"] = None
    bad = F[F["P_flag"].notna() & F.get("P", pd.Series(dtype=float)).notna()] if "P" in F else F.iloc[0:0]
    for _, b in bad.iterrows():
        print(f"  [EXCLUDED from energy] {b['file']}: {b['P_flag']}")
    if len(bad):
        M.add("Energy", "Flights excluded from power/energy", len(bad), "count", len(bad), source="DataFlash BAT",
              note="INVALID -- " + "; ".join(sorted(set(bad["P_flag"]))))
    ok = F[F["P_flag"].isna()]
    hov_ok = ok[ok["purpose"].str.contains("hover", na=False)]
    if "P" in hov_ok and hov_ok["P"].notna().any():
        m, sd, ci, n = mean_sd_ci(hov_ok["P"])
        M.add("Energy", "Hover electrical power", m, "W", n, sd, ci, "DataFlash BAT")
        mass = all_up_mass_g(M)
        if mass:
            M.add("Energy", "Hover power per kg", m / (mass / 1000), "W/kg", n, source="DataFlash BAT + mass")
    if "Jpm" in ok and ok["Jpm"].notna().any():
        m, sd, ci, n = mean_sd_ci(ok["Jpm"])
        energy_store["air"] = ok["Jpm"].dropna().values
        M.add("Energy", "Aerial cost of transport (traverse)", m, "J/m", n, sd, ci, "DataFlash BAT")

    if rep is not None:
        name, att, ctun, modes, win = rep
        a = att[(att["t"] >= win[0]) & (att["t"] <= win[1])]
        f, axs = plt.subplots(2, 1, figsize=(IEEE_COL_IN, 2.8), sharex=True)
        for ax, des, act, lab in ((axs[0], "DesRoll", "Roll", "Roll (deg)"), (axs[1], "DesPitch", "Pitch", "Pitch (deg)")):
            ax.plot(a["t"] - win[0], a[des], "k--", lw=0.7, label="desired")
            ax.plot(a["t"] - win[0], a[act], "k-", lw=0.7, label="actual")
            ax.set_ylabel(lab); ax.grid(alpha=0.3, lw=0.4)
        axs[0].legend(frameon=False, ncol=2); axs[1].set_xlabel("Time in hover window (s)")
        f.savefig(out / "fig_hover_attitude.pdf"); plt.close(f)
        if ctun is not None and {"Alt", "DAlt"} <= set(ctun):
            c = ctun[(ctun["t"] >= win[0]) & (ctun["t"] <= win[1])]
            f, ax = fig(1.8)
            ax.plot(c["t"] - win[0], c["DAlt"], "k--", lw=0.7, label="target")
            ax.plot(c["t"] - win[0], c["Alt"], "k-", lw=0.7, label="estimated")
            ax.set_xlabel("Time in hover window (s)"); ax.set_ylabel("Altitude (m)")
            ax.legend(frameon=False); ax.grid(alpha=0.3, lw=0.4)
            f.savefig(out / "fig_altitude_hold.pdf"); plt.close(f)


def do_energy_compare(M, out, E):
    if "ground" not in E or "air" not in E:
        return M.skip("ground vs air", "needs both ground_energy.csv and a logged traverse flight")
    g, a = np.asarray(E["ground"]), np.asarray(E["air"])
    ratio = a.mean() / g.mean()
    note = "ratio of means"
    M.add("Energy", "Air / ground cost-of-transport ratio", ratio, "x", f"{len(a)}/{len(g)}",
          source="derived", note=note)
    if len(g) > 1 and len(a) > 1:
        t = stats.ttest_ind(a, g, equal_var=False)
        M.add("Energy", "Welch t-test air vs ground J/m, p-value", float(t.pvalue), "-", f"{len(a)}/{len(g)}",
              source="derived")
    f, ax = fig(2.0)
    means = [g.mean(), a.mean()]
    sds = [g.std(ddof=1) if len(g) > 1 else 0, a.std(ddof=1) if len(a) > 1 else 0]
    ax.bar(["Ground", "Air"], means, yerr=sds, capsize=3, color=["0.75", "0.45"], edgecolor="k", lw=0.5)
    ax.set_yscale("log"); ax.set_ylabel("Cost of transport (J/m)")
    for i, (mm, nn) in enumerate(zip(means, (len(g), len(a)))):
        ax.text(i, mm * 1.15, f"n={nn}", ha="center", fontsize=6)
    ax.grid(axis="y", alpha=0.3, lw=0.4, which="both")
    f.savefig(out / "fig_energy_ground_vs_air.pdf"); plt.close(f)


# ===================================================================== OUTPUT
def fmt(v, digits=3):
    if v is None or (isinstance(v, float) and np.isnan(v)):
        return ""
    if isinstance(v, (int, np.integer)):
        return str(v)
    if abs(v) >= 100:
        return f"{v:.0f}"
    return f"{v:.{digits}g}"


def tex_escape(s):
    return (str(s).replace("\\", r"\textbackslash{}").replace("&", r"\&").replace("%", r"\%")
            .replace("_", r"\_").replace("#", r"\#").replace("^2", r"$^2$").replace("->", r"$\rightarrow$"))


def write_outputs(M, out, inputs):
    df = pd.DataFrame(M.rows)
    df.to_csv(out / "metrics_table.csv", index=False)

    lines = [r"\begin{table}[!t]", r"\centering",
             r"\caption{Measured performance of the prototype (mean $\pm$ SD; 95\% CI; $n$).}",
             r"\label{tab:metrics}", r"\footnotesize", r"\begin{tabular}{lrrl}", r"\hline",
             r"Metric & Value & 95\% CI & $n$ \\", r"\hline"]
    for grp, g in df.groupby("group", sort=False):
        lines.append(rf"\multicolumn{{4}}{{l}}{{\textit{{{tex_escape(grp)}}}}} \\")
        for _, r in g.iterrows():
            if str(r["note"]).startswith("INVALID"):
                continue                                   # never print an invalid number in the paper table
            val = fmt(r["value"]) + (rf" $\pm$ {fmt(r['sd'])}" if r["sd"] is not None and not pd.isna(r["sd"]) else "")
            ci = (f"[{fmt(r['ci_low'])}, {fmt(r['ci_high'])}]"
                  if r["ci_low"] is not None and not pd.isna(r["ci_low"]) else "--")
            lines.append(rf"{tex_escape(r['metric'])} ({tex_escape(r['unit'])}) & {val} & {ci} & {r['n'] if r['n'] is not None else ''} \\")
    lines += [r"\hline", r"\end{tabular}", r"\end{table}"]
    (out / "metrics_table.tex").write_text("\n".join(lines) + "\n")

    try:
        commit = subprocess.run(["git", "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()
    except Exception:
        commit = ""
    manifest = dict(generated=dt.datetime.now().isoformat(timespec="seconds"),
                    script_version=SCRIPT_VERSION, git_commit=commit,
                    inputs={str(p): sha256(p) for p in inputs},
                    not_measured=[{"section": a, "reason": b} for a, b in M.missing],
                    invalid=[r["metric"] for r in M.rows if str(r["note"]).startswith("INVALID")])
    (out / "metrics_manifest.json").write_text(json.dumps(manifest, indent=2))
    return df


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--tests", default="hardware/tests", type=Path)
    ap.add_argument("--logs", default="hardware/tests/logs", type=Path)
    ap.add_argument("--serial", default="hardware/tests/serial", type=Path)
    ap.add_argument("--out", default="results", type=Path)
    ap.add_argument("--failsafe-ms", default=400, type=int)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    M, E = Metrics(), {}
    print("[mass]");       do_mass(a.tests, M)
    print("[thrust]");     do_thrust(a.tests, M, a.out)
    print("[ground]");     do_ground(a.tests, M, a.out, E)
    print("[rack]");       do_rack(a.tests, M, a.out)
    print("[pick]");       do_pick(a.tests, M, a.out)
    print("[transition]"); do_transition(a.tests, M)
    print("[serial]");     do_serial(a.serial, M, a.out, a.failsafe_ms)
    print("[flights]");    do_flights(a.tests, a.logs, M, a.out, E)
    print("[energy]");     do_energy_compare(M, a.out, E)

    inputs = sorted([p for p in a.tests.glob("*.csv")] +
                    ([p for p in a.logs.glob("*") if p.is_file()] if a.logs.exists() else []) +
                    ([p for p in a.serial.glob("*.csv")] if a.serial.exists() else []))
    df = write_outputs(M, a.out, inputs)

    print(f"\n{len(df)} metrics written to {a.out}/metrics_table.csv and .tex")
    if M.missing:
        print("NOT MEASURED (these stay out of the paper until measured):")
        for s, why in M.missing:
            print(f"  - {s}: {why}")
    bad = [r["metric"] for r in M.rows if str(r["note"]).startswith("INVALID")]
    if bad:
        print("INVALID (excluded from .tex):", "; ".join(bad))
    return 0


if __name__ == "__main__":
    sys.exit(main())
