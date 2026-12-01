# Quick start

Run these commands from the repository root after cloning the repository or extracting its source ZIP. Use Python 3.10. A GPU, camera and robot are unnecessary for the Python examples.

## Verify the FPGA evidence

The trace verifiers use Python’s standard library, so you can start before installing dependencies.

```sh
python scripts/analyze_pause_replay.py evidence/crosslink_pause/digital.csv --check evidence/crosslink_pause/verified_result.json
python scripts/analyze_digital_pause.py
```

The first command prints the live-camera trace report. Look for `status: pass`, `prestop_bus_b_goals: 132` and `goals_suppressed: 264`. The second verifies three clear trials and nine PAUSE trials and reports a 0.403 ms median from frame completion to the first changed hold write. [Timing endpoints and trial files](reproduce-results.md)

## Set up the Python examples

Create a virtual environment using `python` on Windows or `python3` on macOS and Linux. Check the version first if your machine has several Python installations.

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-dev.txt
```

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements-dev.txt
```

In PowerShell, use `.\.venv\Scripts\python.exe` in place of `python` for the commands below. This runs the correct interpreter without activating the environment.

```sh
python -m examples.follower_mapping
python -m pytest -q
python scripts/evaluate_pause_avoid_decoder.py --output build/synthetic-markers
```

The mapping example prints the copy and mirror joint targets shown in the [project overview](project.md#try-the-copy-and-mirror-mapping). The marker evaluation should report 32 positive cases and 31 negative cases, all passing. `build/synthetic-markers/summary.json` gives the counts and `gallery.png` shows selected annotated frames. Use a new output directory for each run.

## Choose a next step

- Run the evaluator on four labelled input images and inspect each decision. [Marker tutorial](marker-tutorial.md)
- Run the raster fault and command-arbitration fixtures in Questa. [FPGA simulation guide](../fpga/README.md)
- Compare the stored-frame result with the live-camera trace and recompute the host timing statistics. [Reproduction guide](reproduce-results.md)
