# Author: Adam Oubtrou
import argparse
import json
import math
import time
from pathlib import Path

import requests

from controller import green_seconds, load_controller
from topology import load_active
from traffic_features import APPROACHES, approaches_of

MIN_GREEN_S = 10
MAX_GREEN_S = 90


def gui_setting(key, fallback):
    try:
        return json.loads((Path(__file__).resolve().parent / "gui_config.json").read_text())[key]
    except (OSError, ValueError, KeyError):
        return fallback


def read_counts(counts_dir, max_age_s, active="AB"):
    counts, stale = {}, []
    now = time.time()
    in_use = set(approaches_of(active))
    for a in APPROACHES:
        if a not in in_use:
            counts[a] = 0.0
            continue
        p = Path(counts_dir) / f"{a}.json"
        try:
            d = json.loads(p.read_text())
            v = float(d["cars"])
            if not math.isfinite(v) or v < 0 or now - float(d["updated_at"]) > max_age_s:
                stale.append(a)
                counts[a] = 0.0
            else:
                counts[a] = v
        except (OSError, ValueError, TypeError, KeyError):
            stale.append(a)
            counts[a] = 0.0
    return counts, stale


def green_to_ns_ew(G1, G2, phase1_axis):
    return (G1, G2) if phase1_axis == "NS" else (G2, G1)


def clamp_green(value, label):
    v = min(MAX_GREEN_S, max(MIN_GREEN_S, int(round(value))))
    if v != value:
        print(f"  WARNING: {label} green {value} adjusted to {v} (firmware allows {MIN_GREEN_S}-{MAX_GREEN_S}s)")
    return v


def send_timing(url, ns_s, ew_s, sequence, timeout=3.0):
    try:
        r = requests.get(url, params={"ns": ns_s, "ew": ew_s, "sequence": sequence}, timeout=timeout)
        if r.status_code != 200:
            print(f"  WARNING: {url} rejected the command ({r.status_code}): {r.text}")
            return False
        if not r.text.strip().upper().startswith("ACK"):
            print(f"  WARNING: {url} answered without ACK, so it may not have applied the timing "
                  "(old firmware? re-flash the updated Intersection .ino)")
            return False
        return True
    except requests.RequestException as e:
        print(f"  WARNING: couldn't reach {url}: {e}")
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", required=True)
    ap.add_argument("--counts-dir", default=str(Path(__file__).resolve().parent / "counts"),
                    help="default: the counts/ folder next to this script (where run_cameras.py writes)")
    ap.add_argument("--intersections", choices=["AB", "A", "B"], default=None,
                    help="which intersections exist: AB (both), or just A or B, in which case that one is the whole network. "
                         "Default = the setting made in the GUI (network.json, else AB)")
    ap.add_argument("--esp-a-url", default="", help="required unless intersection A is not in use")
    ap.add_argument("--esp-b-url", default="", help="required unless intersection B is not in use")
    ap.add_argument("--control-interval", type=float, default=None,
                    help="seconds; default = control_interval in gui_config.json (else 120)")
    ap.add_argument("--clearance-a", type=float, default=None,
                    help="yellow+all-red seconds the ESP32 adds at A; default = value the model was trained with")
    ap.add_argument("--clearance-b", type=float, default=None,
                    help="yellow+all-red seconds the ESP32 adds at B; default = value the model was trained with")
    ap.add_argument("--phase1-axis-a", choices=["NS", "EW"], default=None,
                    help="override; default is the value stored in the model's config")
    ap.add_argument("--phase1-axis-b", choices=["NS", "EW"], default=None,
                    help="override; default is the value stored in the model's config")
    ap.add_argument("--max-count-age", type=float, default=None,
                    help="a count file older than this (s) is treated as stale; default = gui_config.json (else 180). "
                         "Never less than 1.5 x the control interval, as in the GUI")
    ap.add_argument("--max-stale-approaches", type=int, default=None,
                    help="if more than this many approaches are stale at once, send the default timing "
                         "instead of acting on a mostly-missing reading; default = max_stale in gui_config.json (else 2)")
    ap.add_argument("--once", action="store_true", help="run a single cycle and exit (for testing)")
    ap.add_argument("--log-file", default="orchestrator_log.csv")
    args = ap.parse_args()
    active = args.intersections or load_active()
    for inter, url in (("A", args.esp_a_url), ("B", args.esp_b_url)):
        if inter in active and not url:
            ap.error(f"--esp-{inter.lower()}-url is required because intersection {inter} is in use (network: {active})")
    print(f"Network: {'two intersections (A and B)' if active == 'AB' else f'one intersection ({active}) is the whole network'}")
    if args.control_interval is None:
        args.control_interval = float(gui_setting("control_interval", 120.0))
    if args.max_stale_approaches is None:
        args.max_stale_approaches = int(gui_setting("max_stale", 2))
    if args.max_count_age is None:
        args.max_count_age = float(gui_setting("max_count_age", 180.0))
    args.max_count_age = max(args.max_count_age, 1.5 * args.control_interval)

    controller = load_controller(args.model)
    model_axes = controller.cfg["phase1_axis"]
    axis_a = args.phase1_axis_a or model_axes["A"]
    axis_b = args.phase1_axis_b or model_axes["B"]
    for inter, got in (("A", axis_a), ("B", axis_b)):
        if inter in active and got != model_axes[inter]:
            print(f"WARNING: phase 1 at intersection {inter} is {got} here but "
                  f"{model_axes[inter]} in the model config -- the model was trained with the latter.")
    clr_a = args.clearance_a if args.clearance_a is not None else controller.cfg["clearance_s"]["A"]
    clr_b = args.clearance_b if args.clearance_b is not None else controller.cfg["clearance_s"]["B"]
    for inter, got in (("A", clr_a), ("B", clr_b)):
        if inter in active and abs(got - controller.cfg["clearance_s"][inter]) > 0.5:
            print(f"WARNING: clearance at {inter} is {got}s here but {controller.cfg['clearance_s'][inter]}s in the "
                  f"model config. Make sure {got}s is what the ESP32 firmware really uses.")
    current = {"cycle_A": 90.0, "green1_frac_A": 0.5, "cycle_B": 90.0, "green1_frac_B": 0.5}
    sequence = [int(time.time())]
    log_path = Path(args.log_file)
    if not log_path.exists():
        log_path.write_text("t,fallback,stale_count," +
                            ",".join(APPROACHES) +
                            ",cycle_A,green1_frac_A,cycle_B,green1_frac_B,ns_A,ew_A,ns_B,ew_B,sequence\n")

    while True:
        t0 = time.time()
        try:
            counts, stale = read_counts(args.counts_dir, args.max_count_age, active)
            if stale:
                print(f"stale/missing counts for: {stale}")

            if len(stale) > args.max_stale_approaches:
                print("Too many stale approaches -- sending default timing, not a guess.")
                cmd = dict(controller.default, fallback=True)
            else:
                cmd = controller.choose(counts, window_s=args.control_interval, current=current, stale=stale, active=active)
                if not cmd["fallback"]:
                    current = {k: cmd[k] for k in ("cycle_A", "green1_frac_A", "cycle_B", "green1_frac_B")}

            G1_A, G2_A = green_seconds(cmd["cycle_A"], cmd["green1_frac_A"], clr_a)
            G1_B, G2_B = green_seconds(cmd["cycle_B"], cmd["green1_frac_B"], clr_b)
            ns_A, ew_A = green_to_ns_ew(G1_A, G2_A, axis_a)
            ns_B, ew_B = green_to_ns_ew(G1_B, G2_B, axis_b)
            ns_A, ew_A = clamp_green(ns_A, "A NS"), clamp_green(ew_A, "A EW")
            ns_B, ew_B = clamp_green(ns_B, "B NS"), clamp_green(ew_B, "B EW")

            sequence[0] += 1
            print("-> " + " | ".join(f"{i}: ns={ns}s ew={ew}s" for i, ns, ew in (("A", ns_A, ew_A), ("B", ns_B, ew_B)) if i in active) +
                  f" (seq={sequence[0]}, fallback={cmd['fallback']})")
            ok_a = send_timing(args.esp_a_url, ns_A, ew_A, sequence[0]) if "A" in active else True
            ok_b = send_timing(args.esp_b_url, ns_B, ew_B, sequence[0]) if "B" in active else True
            if not (ok_a and ok_b):
                print("  an ESP32 did not confirm -- it'll keep running its "
                     "last known timing until the next successful update. After 6 minutes with no valid command the "
                  "firmware switches to its own default timing.")

            with open(log_path, "a") as f:
                row = [str(t0), str(cmd["fallback"]), str(len(stale))]
                row += [f"{counts[a]:.1f}" for a in APPROACHES]
                row += [f"{cmd['cycle_A']:.1f}" if "A" in active else "", f"{cmd['green1_frac_A']:.3f}" if "A" in active else "",
                       f"{cmd['cycle_B']:.1f}" if "B" in active else "", f"{cmd['green1_frac_B']:.3f}" if "B" in active else "",
                       str(ns_A) if "A" in active else "", str(ew_A) if "A" in active else "",
                       str(ns_B) if "B" in active else "", str(ew_B) if "B" in active else "", str(sequence[0])]
                f.write(",".join(row) + "\n")
        except Exception as e: 
            if args.once:
                raise
            print(f"  ERROR in control cycle ({type(e).__name__}: {e}) -- skipping this interval")

        if args.once:
            break
        sleep_s = max(0.0, args.control_interval - (time.time() - t0))
        time.sleep(sleep_s)


if __name__ == "__main__":
    main()
