# Physical test records

**Start with [`BENCH_CHECKLIST.md`](BENCH_CHECKLIST.md).** Fill in the CSVs in this folder, put Pixhawk `.bin` logs in `logs/` and serial captures in `serial/`, then run `python scripts/analyse_robot.py`. The analysis reads the CSVs and nothing else. The tables below are the older free-form templates, kept for notes.

| CSV | Test |
|---|---|
| `mass_budget.csv`, `cg_balance.csv` | Mass per item and all-up; CG with the arm retracted and extended |
| `static_thrust.csv` | Thrust, current and temperature per motor at 25–100 % |
| `ground_runs_3m.csv`, `ground_energy.csv` | Speed and drift; cost of transport on the ground |
| `rack_calibration.csv` | Displacement against commanded angle, both approach directions |
| `pick_place_trials.csv`, `cargo_types.csv` | 30 trials in a fixed shuffled order (seed 20261208) |
| `mode_transition.csv` | Ground-to-air and air-to-ground transition times |
| `flights_index.csv` | One row per `.bin` in `logs/` |
| `o1_link_test.csv` | ESP32 ⇄ Pixhawk link test, see `docs/09` |


One file per measurement session. Raw numbers, the conditions, and what was concluded
— so a result can be trusted later or thrown out for a stated reason.

Templates below. Replace the bracketed fields; do not delete the units.

## Static thrust test

Accepted limitation A1 — fill in if you measure it. Props on, frame inverted and restrained, or hung
from a scale.

| Field | Value |
|---|---|
| Date | |
| Battery | GenX 4S 6800 mAh 20C–40C, resting voltage ___ V |
| Propellers | 1045 / 8045 / 9045 |
| All-up mass | ___ g |
| Thrust, all four at 100% | ___ g |
| **Thrust-to-weight** | ___ : 1 — **2:1 minimum** |
| Pack voltage under full throttle | ___ V |
| Motor case temperature after 30 s | ___ °C |
| Verdict | |

Record the motor temperature. On a 4S pack with 1045s this is the number that reveals
the overload, not the thrust figure.

## Centre of gravity

Accepted limitation A3 — fill in if you measure it.

| Field | Value |
|---|---|
| Date | |
| Balance point, measured from rotor centroid | ___ mm fore / aft |
| Arm position during the measurement | retracted (180°) / extended (40°) |
| Battery position | |
| CG shift between arm retracted and extended | ___ mm |
| Verdict | |

Measure in **both** arm positions. A CG that moves when the rack travels is the aerial
manipulation problem in one number.

## Servo rail under load

Issue B2 — **blocking**. Probe at the UBEC output, with the arm lifting a real load.

| Field | Value |
|---|---|
| Date | |
| UBEC rating as fitted | 5 V 3 A |
| No-load output | ___ V |
| Minimum during a loaded rack lift | ___ V |
| Minimum with rack lifting and gripper closing together | ___ V |
| Servo stall or gripper relax observed | yes / no |
| **Below 4.8 V at any point** | yes / no — fit a ≥ 6 A BEC |
| Verdict | |

Test with a payload in the gripper. An unloaded sweep draws a fraction of stall
current and will pass even when the rail is badly under-rated.

## Drive pack voltage under load

Accepted limitation A4. Measure at the L298N motor terminals *while driving*, not at rest.

| Field | Value |
|---|---|
| Date | |
| Resting pack voltage | ___ V |
| Voltage, all four motors at 100% duty, wheels loaded | ___ V |
| Voltage, `combo` running (drive + arm) | ___ V |
| ESP32 reset observed | yes / no |
| Verdict | |
