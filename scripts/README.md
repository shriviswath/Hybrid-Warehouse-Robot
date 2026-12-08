# Scripts

| Script | Does |
|---|---|
| `capture_serial.py` | Saves the firmware's 50 Hz CSV logger lines to `hardware/tests/serial/`, dropping debug lines |
| `analyse_robot.py` | Reads the CSVs in `hardware/tests/`, the Pixhawk logs in `hardware/tests/logs/` and the serial captures. Writes `results/metrics_table.{csv,tex}`, `metrics_manifest.json` and `fig_*.pdf` |
| `selftest_synthetic.py` | **Software test only.** Runs the analysis on random synthetic data in a temporary folder. Its numbers are not results and must never be reported |

```bash
pip install -r scripts/requirements.txt
python scripts/selftest_synthetic.py          # once, to prove the toolchain works
python scripts/analyse_robot.py               # on real data
```

## How the analysis handles your data

- **Empty sections are skipped, never filled.** The console and `metrics_manifest.json` list every section that is NOT MEASURED.
- Continuous metrics are reported as mean ± sample SD with a two-sided 95 % t-interval. Success rates use a 95 % Wilson interval. The air-versus-ground cost of transport uses Welch's t-test.
- **Power-module guard.** A flight log whose mean current while airborne is under 3 A, or one not marked `pm_measures_esc_current = yes` in `flights_index.csv`, is excluded from every power and energy number. The exclusion is reported, so you can see it happened.
- Hover attitude error is the RMS of desired minus actual roll and pitch (`ATT`). Altitude error is the RMS of `CTUN.Alt − DAlt` in ALT_HOLD only. Both are computed per flight, then reported as the mean across flights. If you leave the window empty in `flights_index.csv`, the script picks the longest stretch above 0.5 m and trims 3 s from each end.
- `metrics_manifest.json` holds the SHA-256 of every input file and the git commit. Cite the commit in the paper so each number traces back to its data.
- Figures are vector PDFs, 3.5 in wide (one IEEE column), with embedded TrueType fonts.
- What the serial log cannot measure: phone-to-wheel latency, because the command and the duty are sampled in the same 20 ms tick. Use slow-motion video for that (checklist step 9).
