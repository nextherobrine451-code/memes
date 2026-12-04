_Author: Adam Oubtrou_

# Automated adaptive-vs-baseline experiment

Goal: measure whether the adaptive controller lowers the average wait per car across the network compared with the fixed baseline plan.
This is separate from the professors' demo screen.

## Run it
1. Set up the rig as for a normal run: cameras and stop lines set, boards reachable, "Send to lights" ON.
2. Edit `experiment_plan.json` (scenarios, number of pairs, block length). Then:

       python gui_app.py --experiment experiment_plan.json

3. Leave it. Optional status page: http://127.0.0.1:5000/experiment (progress, current block, invalid blocks, Stop button).
4. At the start of each block the page says LOAD NOW and gives you `prep_s` seconds. Load the traffic pattern named in the note.
   (If you can feed the belts automatically, set `prep_s` to 0.)
5. If it is interrupted: `python gui_app.py --resume runs/<run folder>` continues where it stopped.
6. When it finishes it writes `runs/<run folder>/report.md` (plus `cars.csv`, `blocks.csv`, `wait_by_scenario.png`, `wait_over_time.png`).
   Re-run the analysis any time with `python analyze.py runs/<run folder>`.

## What it does by itself
- Alternates adaptive and baseline blocks, random order inside each pair, scenarios in random order (fixed by `seed`).
- Switches the mode, resets the controller's memory, sends the baseline plan at every block start, and starts a fresh count window.
- Ignores the first `warmup_s` of each block, then waits `drain_s` between blocks for the queues to clear.
- Marks a block invalid if a camera or board is unhealthy for more than 10 s, a board rejects a timing, or the controller falls back; repeats it (up to `max_retries`).
- Waits (up to 30 min) at the start until cameras, stop lines, detector and boards are ready.
- Logs every car's first sighting and crossing, every light phase change, every window and every send to `events.jsonl`.
- At the end it puts the system back in normal adaptive mode.

## Definitions
- **Baseline** = the `startup_green` plan in the active policy file (`policy_belt.json`: A 38 s/28 s, B 35 s/50 s). Change it there if the baseline should be something else.
- **Wait per car** = seconds between first sighting and crossing the stop line during which that lane's light was red or all-red. Yellow does not count.
- Results are paired per scenario; the overall row weights scenarios equally.

## One intersection
In one-intersection mode (see `ONE_OR_TWO_INTERSECTIONS.md`) the experiment measures only that intersection: only its 4 cameras and its board are required and logged. Pick the mode before you start, it can't be changed during a run. The network is saved in the run folder (`network.json`); `--resume` refuses to continue if the network is different now, and the report states which intersection was measured.

## Before the long run
1. Run `validation_plan.json` once. Time about 20 cars by hand and compare with `cars.csv` (column `red_wait_s`). If the camera tracker loses or re-creates car IDs often, the data-quality section of the report will show it.
2. Check that all 8 cameras are set. If some approaches have no camera, set `"require_all_cameras": false` in the plan; the measurement then only covers the approaches that have cameras.

## Not automated
- Placing cars on the belts (unless you automate it).
- Checking the camera counts against a manual count.

## Plots
- `wait_by_scenario.png`: baseline vs adaptive average wait per scenario, with the % change on top.
- `wait_over_time.png`: running average wait per car since warmup ended, one panel per scenario, one line per mode, averaged over blocks. Bands are +/-1 std dev across blocks. The right-hand end of each line is the overall average used in the report. A line only appears once 8 cars have crossed.
- If a plot fails, `analyze.py` prints a warning instead of skipping it silently.

## Quick checks
- `python analyze.py --selftest` verifies the wait calculation and the comparison maths on a small synthetic run with known answers, and checks that both plots are written.
