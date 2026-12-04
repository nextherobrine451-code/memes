# Author: Adam Oubtrou
import numpy as np
from controller import green_seconds
from policy import PolicyController
from traffic_features import APPROACHES
from orchestrator import green_to_ns_ew
YF, YEL = 0.0, 4
BASE = {"A": (30, 30), "B": (30, 30)}
CLR, WIN, DEC = 12, 40, None

def run(ctl, rate, N, minutes, off_seed, stage=None):
    T = minutes * 60; rng = np.random.default_rng(off_seed)
    ns_ew = dict(BASE); pend = {}; pos = {I: int(rng.integers(0, sum(BASE[I]) + CLR)) for I in "AB"}
    cr = {a: 0.0 for a in APPROACHES}; cross = {a: [] for a in APPROACHES}; stopped = crossed = 0.0
    cur = {"cycle_A": 90., "green1_frac_A": .5, "cycle_B": 90., "green1_frac_B": .5}
    for t in range(T):
        if ctl and t > 0 and t % (DEC or WIN) == 0:
            cmd = ctl.choose({a: sum(cross[a][-WIN:]) for a in APPROACHES}, window_s=WIN, current=cur)
            cur = {k: cmd[k] for k in cur}
            for I in "AB":
                g1, g2 = green_seconds(cur[f"cycle_{I}"], cur[f"green1_frac_{I}"], CLR)
                pend[I] = green_to_ns_ew(g1, g2, ctl.cfg["phase1_axis"][I])
        for I in "AB":
            ns, ew = ns_ew[I]; cyc = ns + ew + CLR
            if pos[I] >= cyc:
                pos[I] = 0
                if I in pend: ns_ew[I] = pend.pop(I); ns, ew = ns_ew[I]; cyc = ns + ew + CLR
            c = pos[I]; pos[I] += 1
            ax = "NS" if c < ns else ("EW" if ns + CLR/2 <= c < ns + CLR/2 + ew else None); sp = 1.0
            if YF and ns <= c < ns + YEL: ax, sp = "NS", YF
            if YF and ns + CLR/2 + ew <= c < ns + CLR/2 + ew + YEL: ax, sp = "EW", YF
            for l in ("NS_SB", "NS_NB", "EW_WB", "EW_EB"):
                a = f"{l[:2]}_{I}_{l[3:]}"; s = 0
                rr = rate(t, a)
                if l[:2] == ax: cr[a] += rr * sp; s = int(cr[a]); cr[a] -= s
                if not (l[:2] == ax and sp > 0): stopped += N(a, rr)
                cross[a].append(s); crossed += s
    return stopped / max(crossed, 1)

R = lambda cars_per_2min: cars_per_2min / 120
SC = {"NS belts fast, EW slow": lambda t, a: R(20 if a.startswith("NS") else 6),
      "SB fast, NB slow":      lambda t, a: R(24 if a.endswith("SB") else 6),
      "one lane only":         lambda t, a: R(14 if a == "NS_A_SB" else 0),
      "flip at half time":     lambda t, a: R(20 if a.startswith("NS") else 6) if t < 240 else R(6 if a.startswith("NS") else 20)}
if __name__ == "__main__":
    N = lambda a, r: 4.0
    V = {"current policy": dict(),
         "belt mode, free cycle": dict(belt_mode=True, startup_loss=0, discharge_rate=0.25),
         "belt mode, cycle fixed at 72 s": dict(belt_mode=True, startup_loss=0, discharge_rate=0.25, min_cycle=72, max_cycle=72)}
    print("rig model, 8-min runs, 12 random light start offsets; avg stopped time per car (s)")
    for name, sc in SC.items():
        fx = np.mean([run(None, sc, N, 8, s) for s in range(12)]); row = f"{name:24s} fixed {fx:5.1f}"
        for vn, cfg in V.items():
            v = np.mean([run(PolicyController(dict({"discharge_rate": 1.0}, **cfg)), sc, N, 8, s) for s in range(12)])
            row += f" | {vn}: {v:5.1f} ({100*(1-v/fx):+.0f}%)"
        print(row)
