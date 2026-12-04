# Four-lane belt control (rev 7)

Each intersection's ESP32 now drives **four motor controllers, one motor each**: North, South, East, West.
Every lane has its own speed, mode, minimum start power, brake/coast and reverse setting.
Only the yellow creep % and the ramp time are shared (the yellow % must match `yellow_speed_frac` in the policy).
The traffic lights are unchanged: N and S follow the N/S light, E and W follow the E/W light.

## Wiring (both ESP32s are identical)

| Lane | PWM | IN1 | IN2 |
|------|-----|-----|-----|
| N    | 25  | 26  | 27  |  (same pins the old N/S motor used)
| S    | 4   | 21  | 5   |
| E    | 32  | 33  | 22  |  (same pins the old E/W motor used)
| W    | 15  | 2   | 12  |

Wire all four controllers' STBY inputs together to pin **23**. Share GND between the ESP32 and every controller.
Pins 2, 5, 12, 15 are ESP32 boot-strapping pins. They are fine with TB6612-style inputs (internal pull-down), but if a board
won't boot or won't flash with the motor wiring attached, move that lane to another free pin in `LANE_PINS` at the top of the sketch.
These pin choices were made without seeing your hardware: edit the `LANE_PINS` table if your wiring differs.

## What changed
- `Intersection1.ino` / `Intersection2.ino`: per-lane motor state, `/motor` takes per-lane arguments, `/state` reports per-lane values.
  Re-flash both boards. Old saved NS/EW belt settings are used as the starting values for each axis's lanes.
- `belt_control.py` and `belts.html`: four lane cards per intersection, per-lane test buttons, "test all four" button.
- Setting names are now `speed_n|s|e|w`, `mode_n|s|e|w`, `rev_n|s|e|w`, `min_power_n|s|e|w`, `brake_n|s|e|w`, plus shared `yellow` and `ramp`.
  The firmware still accepts the old `ns`/`ew`, `mode_ns`/`mode_ew`, `rev_ns`/`rev_ew`, `min_power`, `brake` arguments (they set the lanes of that axis).
  Test: `/motor?test=3` runs N, S, E, W in turn; add `&test_lane=0..3` (N, S, E, W) for one lane.
- Everything else (cameras, policy, experiment, light timing) is untouched.
