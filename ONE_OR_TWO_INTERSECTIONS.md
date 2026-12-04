# One intersection or two (rev 7)

The system now works with either one intersection or two. Pick it in the GUI, no restart needed.

## How to switch
In the monitor (`gui_app.py`), left panel, **Network**:
- **Two intersections (A + B)**: as before.
- **One intersection**, then choose **A** or **B**. That intersection is treated as the whole network.

The belt page (`/belts`, or `belt_app.py` on its own) has the same control. Both read and write the same setting, stored in
`network.json` (`network_demo.json` in demo mode), so a change on one page shows up on the other.
If the file is missing the system starts in two-intersection mode.

## What "one intersection" changes
- Only that intersection's 4 cameras are opened, counted and shown. The other one's cameras are never connected, and their IP addresses stay saved.
- Only that intersection's ESP32 is polled and sent timings. The other board is never contacted.
- The "no fresh count" check ignores the other intersection's cameras, so it no longer forces default timing.
- The controller decides only for the intersection in use. Its result is identical to what it computes in two-intersection mode.
- "Send to lights" only needs the IP of the intersection in use.
- Startup check, alerts, Settings (clearance), the evaluator screen (`/demo`) and the log only show the intersection in use.
- Belts: only that intersection's belt card is shown, "Link A and B" is hidden, and changes/tests for the other one are refused.
  **Emergency stop** still also goes to the other board if it has an address saved (best effort), so a belt that is still powered cannot keep running.
- Experiment runner: preflight, health checks and the measurement cover only the intersection in use (the network is recorded in the run's `meta` event).
- `orchestrator.py` (command line): `--intersections A|B|AB`. Default is the GUI setting. `--esp-a-url` / `--esp-b-url` are only required for intersections in use.

## When you switch
The controller forgets what it has learned, the counting window restarts, cameras reconnect, and the next timing is calculated after one window.
Nothing is sent right away. The board of an intersection that just left the network keeps running its last timing
(then its own default after 6 minutes with no command). If "Send to lights" is ON the GUI asks you to confirm first.
You cannot switch while an experiment is running. This is enforced on both pages, including a standalone `belt_app.py` (the runner writes a heartbeat file `experiment.lock`; a stale one expires after 30 s).

## Notes
- The detector still processes a fixed batch of 8 camera slots (the OpenVINO export is built for 8). The 4 unused slots get blank frames, so one-intersection mode is not faster.
- The linear `model.json` (not the policy files) was trained on both intersections together. In one-intersection mode it still works, with the missing intersection at zero demand, but the policy files (`policy_belt.json`) are the intended choice.
