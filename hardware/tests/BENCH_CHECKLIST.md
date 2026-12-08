# Two-day bench checklist

Each day runs from the fastest job to the slowest. There are two exceptions, both for safety. Everything without props happens on Day 1, and everything with props happens on Day 2. The firmware flash is also step 0 because every ground test depends on it.

Every row of every CSV gets a date. Never type a number you did not read off an instrument. If something was not measured, leave the cell empty and the analysis script will report it as NOT MEASURED.

## Kit

- 1 g kitchen scale and a 10 kg luggage scale
- calipers
- tape measure and masking tape (for marking the 3 m track and a 10 mm grid)
- multimeter
- **inline RC watt meter, ≥ 60 A, XT60** (about ₹600)
- a phone that records slow-motion video at 240 fps
- IR thermometer
- laptop with `pip install -r scripts/requirements.txt`
- **5–6 V ≥ 6 A BEC fitted in place of the 3 A UBEC** (issue B2). Fit it before the pick-and-place trials, or log the servo-rail volts for every trial.

## Day 1: no props

| # | Job | Time | Output |
|---|---|---|---|
| 0 | Flash patched `firmware/hybridbot`. Check that the boot line reads `drive duty cap 153 (TT=1)` and that CSV rows stream. **First read the label on one drive motor.** If it is a 12 V motor, set `DRIVE_MOTOR_TT 0` and record the part number | 15 min | — |
| 1 | **Copy every `.bin` off the Pixhawk SD card** into `hardware/tests/logs/` (Mission Planner → DataFlash Logs → Download All). Add one row per log to `flights_index.csv` | 10 min | existing flight evidence |
| 2 | CG: balance the vehicle on a dowel along its fore–aft axis, with the arm retracted and then extended, 3 times each | 20 min | `cg_balance.csv` |
| 3 | Mass: weigh every item 3 times (all units of an item together), then weigh the whole vehicle all-up in both arm states | 45 min | `mass_budget.csv` |
| 4 | Rack calibration: mark a zero line at 180°, step through 8 angles from each direction, 3 rounds, measuring with calipers | 40 min | `rack_calibration.csv` |
| 5 | Ground 3 m runs: 10 runs on a taped track, alternating forward and reverse. Start `python scripts/capture_serial.py COMx --tag ground3m` first. Use stopwatch or video, and measure lateral drift at 3 m | 40 min | `ground_runs_3m.csv` + serial |
| 6 | Link-loss failsafe: wheels off the ground, drive at a steady speed, then turn the phone's WiFi **off** (do not close the tab). Repeat 10 times with serial capture running | 20 min | serial |
| 7 | Ground energy: put the watt meter between the pack and the vehicle (ESCs disarmed). Drive laps of a measured loop for ≥ 120 s per run, 5 runs. Record Wh, or mAh and average voltage | 50 min | `ground_energy.csv` |
| 8 | Pick-and-place: define cargo types A, B and C in `cargo_types.csv`. Run the 30 trials **in the pre-shuffled order** in the CSV. Film overhead over the grid. Placement error is x and y of the cargo centre relative to the target mark | 2.5 h | `pick_place_trials.csv` |
| 9 | Optional: end-to-end latency. Film the phone screen and a wheel at 240 fps and count frames from the tap to the first wheel motion, 20 times | 30 min | add to notes |

## Day 2: props on, in an open space, with an RC safety pilot

| # | Job | Time | Output |
|---|---|---|---|
| 10 | **Power-module check, which decides whether any energy number is valid.** The netlist has the PM *after* the PDB, so it measures only the Pixhawk's own current. Props off, armed, motors at about 20 % in Motor Test: if Mission Planner shows < 3 A, the PM is not in the ESC path. Either rewire it as **pack → PM → PDB** (check the PM's current rating against your measured hover current first), or put the watt meter inline for every flight. Calibrate `BATT_AMP_PERVLT` against the watt meter. Write `yes` or `no` in `pm_measures_esc_current` | 30 min | valid power |
| 11 | O1 link test, props off. Follow [`docs/09-o1-pixhawk-link-test.md`](../../docs/09-o1-pixhawk-link-test.md) and record the results in `o1_link_test.csv`. If step 8 fails, the paper keeps the "independent control channels" framing | 1 h | `o1_link_test.csv` |
| 12 | Mode transitions: 5 ground-to-air and 5 air-to-ground, filmed. Times come from video timestamps, using the start and end events written in the CSV | 45 min | `mode_transition.csv` |
| 13 | Static thrust: frame inverted on the scale and strapped down, or hung from the luggage scale. Run M1 to M4 individually and then all four together, at 25, 50, 75 and 100 %, 3 times each. Take the motor-case temperature after 30 s at 100 %. **Stop if a case is too hot to touch** (issue A2) | 1.5 h | `static_thrust.csv` |
| 14 | Hover: at least 5 flights of ≥ 60 s in ALT_HOLD at about 1.5 m, arming and disarming for each one so each gets its own log. Do 3 with the arm retracted and 2 with it extended | 1.5 h incl. charging | `.bin` + `flights_index.csv` (purpose `hover`) |
| 15 | Aerial traverse: at least 3 straight flights over a taped 8–10 m line. Note the log-time window from the start marker to the end marker (from video, or from the RCIN pitch input) | 1 h | `.bin` + `flights_index.csv` (purpose `traverse`, `traverse_distance_m`) |
| 16 | `python scripts/analyse_robot.py` | 5 min | `results/` |

Pack budget for Day 2: the 6800 mAh pack covers several 60 s hovers per charge, but each recharge at 1C takes about an hour. Start charging the moment a pack lands.

After step 16, commit `hardware/tests/` (including `logs/` and `serial/`) together with `results/`. The commit hash goes in the paper.
