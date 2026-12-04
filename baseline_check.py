# Author: Adam Oubtrou
import argparse, numpy as np, belt_sim as B
from controller import load_controller
B.BASE = {"A": (38, 28), "B": (35, 50)}; N = lambda a, r: 4.0
R = lambda cars_per_2min: cars_per_2min / 120
def phase_rate(table):
    return lambda t, a: R(table(t)[(a[3], a[:2])])
MATCHED = {("A","NS"):14, ("A","EW"):10, ("B","NS"):10, ("B","EW"):14}
FLIPPED = {("A","NS"):8,  ("A","EW"):18, ("B","NS"):18, ("B","EW"):8}
NSHEAVY = {("A","NS"):20, ("A","EW"):6,  ("B","NS"):20, ("B","EW"):6}
def staged(stages, seg_s): return phase_rate(lambda t: stages[min(int(t // seg_s), len(stages) - 1)])
def rand_script(seed, seg_s):
    g = np.random.default_rng(3000 + seed); k = 12 * 60 // seg_s + 1
    tab = {(I, ax): g.uniform(4, 22, k) for I in "AB" for ax in ("NS", "EW")}
    return phase_rate(lambda t: {key: v[min(int(t // seg_s), k - 1)] for key, v in tab.items()})
def paired(script, policy_file, W, minutes, n, cfg_patch=None):
    B.WIN = B.DEC = W; g = []
    for s in range(n):
        sc = script(s); fx = B.run(None, sc, N, minutes, s)
        ctl = load_controller(policy_file)
        if cfg_patch: ctl.cfg.update(cfg_patch)
        g.append(1 - B.run(ctl, sc, N, minutes, s) / fx)
    g = np.array(g); return f"better {np.mean(g>0):4.0%} | worse>1% {np.mean(g<-.01):4.0%} | mean {100*g.mean():+5.1f}% | worst {100*g.min():+5.1f}%"
CASES = [("demand matches the real plan, 8 min", lambda s: staged([MATCHED], 10**6), 8),
         ("steady flipped demand, 8 min",        lambda s: staged([FLIPPED], 10**6), 8),
         ("steady NS-heavy demand, 8 min",       lambda s: staged([NSHEAVY], 10**6), 8),
         ("demo 3 stages x 6 min",               lambda s: staged([MATCHED, FLIPPED, NSHEAVY], 360), 18),
         ("demo 3 stages x 4 min",               lambda s: staged([MATCHED, FLIPPED, NSHEAVY], 240), 12),
         ("random changes every 6 min",          lambda s: rand_script(s, 360), 12)]
if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("policy", nargs="?", default="policy_belt.json")
    ap.add_argument("--yellow", type=float, default=0.0, help="belt speed fraction during yellow in the simulated rig")
    ap.add_argument("--seeds", type=int, default=40); ap.add_argument("--window", type=int, default=97)
    ap.add_argument("--patch", default="", help='JSON of policy cfg overrides, e.g. \'{"yellow_speed_frac": 0}\'')
    a = ap.parse_args(); B.YF = a.yellow
    import json; patch = json.loads(a.patch) if a.patch else None
    print(f"policy {a.policy} | window {a.window} s | simulated yellow creep {a.yellow} | {a.seeds} paired runs per case")
    for name, sc, mins in CASES: print(f"  {name:38s}", paired(sc, a.policy, a.window, mins, a.seeds, patch))
