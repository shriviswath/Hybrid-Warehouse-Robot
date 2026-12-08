#!/usr/bin/env python3
"""
selftest_synthetic.py -- SOFTWARE TEST ONLY. Proves analyse_robot.py runs end to
end. Every number this generates is random and synthetic.

It writes into a throwaway temporary folder and deletes it afterwards. It never
touches hardware/tests/. NOTHING it produces may be reported, plotted in the
paper, or copied into the real CSVs.

    python scripts/selftest_synthetic.py
"""
import csv, math, random, subprocess, sys, tempfile
from pathlib import Path

rng = random.Random(1)
HERE = Path(__file__).resolve().parent


def wcsv(p, header, rows):
    with open(p, "w", newline="") as f:
        w = csv.writer(f); w.writerow(header); w.writerows(rows)


def text_dataflash(path, pm_in_esc_path=True, traverse=False):
    """Minimal ArduPilot text DataFlash log (FMT + ATT/CTUN/BAT/MODE/VIBE)."""
    L = ["FMT, 128, 89, FMT, BBnNZ, Type,Length,Name,Format,Columns",
         "FMT, 129, 0, ATT, Qffff, TimeUS,DesRoll,Roll,DesPitch,Pitch",
         "FMT, 130, 0, CTUN, Qff, TimeUS,DAlt,Alt",
         "FMT, 131, 0, BAT, QBff, TimeUS,Instance,Volt,Curr",
         "FMT, 132, 0, MODE, QBB, TimeUS,Mode,ModeNum",
         "FMT, 133, 0, VIBE, Qfff, TimeUS,VibeX,VibeY,VibeZ"]
    L.append("MODE, 1000000, 2, 2")
    for i in range(0, 900):                       # 90 s at 10 Hz
        t = 1_000_000 + i * 100_000
        s = i / 10
        up = 5 < s < 85
        alt = (1.5 + rng.gauss(0, 0.05)) if up else 0.0
        d = 0.0
        L.append(f"ATT, {t}, {d:.2f}, {rng.gauss(0,1.2):.2f}, {d:.2f}, {rng.gauss(0,1.5):.2f}")
        L.append(f"CTUN, {t}, {1.5 if up else 0:.2f}, {alt:.3f}")
        cur = (rng.gauss(28, 1.5) if up else 0.4) if pm_in_esc_path else 0.35
        L.append(f"BAT, {t}, 0, {15.6 - s*0.004:.3f}, {cur:.2f}")
        L.append(f"VIBE, {t}, {rng.gauss(12,2):.2f}, {rng.gauss(13,2):.2f}, {rng.gauss(18,3):.2f}")
    Path(path).write_text("\n".join(L) + "\n")


def main():
    keep = sys.argv[1] if len(sys.argv) > 1 else None      # optional: folder to keep outputs for inspection
    with tempfile.TemporaryDirectory() as td:
        if keep:
            td = keep; Path(td).mkdir(parents=True, exist_ok=True)
        T = Path(td) / "tests"; Lg = T / "logs"; S = T / "serial"; O = Path(td) / "out"
        for p in (T, Lg, S): p.mkdir(parents=True)
        wcsv(T / "mass_budget.csv", ["item","subsystem","qty","m1_g","m2_g","m3_g"],
             [("battery","power",1,700,701,699),("frame","aerial",1,520,521,520),
              ("ALL_UP_arm_retracted","total",1,2405,2410,2402),("ALL_UP_arm_extended","total",1,2405,2409,2404)])
        wcsv(T / "cg_balance.csv", ["arm_state","trial","cg_offset_mm_fwd_of_rotor_centre"],
             [(a,t,(8 if a.startswith("ret") else 31)+rng.gauss(0,1)) for a in ("retracted_180","extended_40") for t in (1,2,3)])
        wcsv(T / "static_thrust.csv", ["motor_id","trial","throttle_pct","thrust_g","current_A","motor_case_temp_C_after_30s"],
             [(m,t,p,p/100*1150+rng.gauss(0,15),p/100*17+rng.gauss(0,.4),45) for m in ("M1","M2","M3","M4") for t in (1,2,3) for p in (25,50,75,100)])
        wcsv(T / "ground_runs_3m.csv", ["run_id","distance_m","time_s","lateral_drift_cm"],
             [(i,3.0,rng.gauss(6,0.4),rng.gauss(0,8)) for i in range(1,11)])
        wcsv(T / "ground_energy.csv", ["run_id","duration_s","distance_m","energy_Wh"],
             [(i,120,rng.gauss(55,3),rng.gauss(0.45,0.03)) for i in range(1,6)])
        wcsv(T / "rack_calibration.csv", ["cmd_deg","trial","approach","displacement_mm_from_retracted"],
             [(a,t,ap,(180-a)*0.52+rng.gauss(0,0.4)+(0.6 if ap=="from_extended" else 0))
              for ap in ("from_retracted","from_extended") for t in (1,2,3) for a in (180,160,140,120,100,80,60,40)])
        wcsv(T / "pick_place_trials.csv", ["run_id","cargo_type","pick_success","place_success","place_err_x_mm","place_err_y_mm","cycle_time_s"],
             [(f"{c}{k}",c,int(rng.random()<.85),int(rng.random()<.8),rng.gauss(0,6),rng.gauss(0,6),rng.gauss(14,2)) for c in "ABC" for k in range(10)])
        wcsv(T / "mode_transition.csv", ["trial","transition","t_start_s","t_end_s"],
             [(t,tr,10,10+rng.gauss(9,1.5)) for tr in ("G2A","A2G") for t in range(1,6)])
        for i in range(3):
            text_dataflash(Lg / f"hover{i}.log")
        text_dataflash(Lg / "trav0.log")
        text_dataflash(Lg / "bad_pm.log", pm_in_esc_path=False)
        wcsv(T / "flights_index.csv", ["log_file","purpose","window_start_s","window_end_s","traverse_distance_m","pm_measures_esc_current"],
             [(f"hover{i}.log","hover","","","","yes") for i in range(3)] +
             [("trav0.log","traverse",20,30,8.0,"yes"),
              ("bad_pm.log","hover","","","","no")])
        # serial log: streaming, then a link loss while driving
        rows, t, last = [], 0, 0
        duty = 0
        for k in range(1500):
            t = k * 20
            if t < 20000 and k % 3 == 0 and rng.random() > 0.02:
                last = t
            thr = 80 if 2000 < t < 25000 and (t - last) < 400 else 0
            target = 0 if thr == 0 else 140
            duty += max(-12, min(12, target - duty))
            rows.append((t,0,thr,0,duty,duty,180,60,t-last))
        wcsv(S / "synthetic.csv", ["t_ms","mode","thr","str","dutyL","dutyR","rack_cmd","grip_cmd","quiet_ms"], rows)

        r = subprocess.run([sys.executable, str(HERE / "analyse_robot.py"), "--tests", str(T),
                            "--logs", str(Lg), "--serial", str(S), "--out", str(O)], text=True, capture_output=True)
        print(r.stdout[-3000:]); print(r.stderr[-3000:])
        assert r.returncode == 0, "analysis crashed"
        figs = sorted(p.name for p in O.glob("fig_*.pdf"))
        print("figures:", figs)
        assert (O / "metrics_table.tex").exists() and (O / "metrics_manifest.json").exists()
        assert len(figs) >= 8, figs
        print("SELFTEST PASSED (synthetic data -- not results)")


if __name__ == "__main__":
    main()
