# Author: Adam Oubtrou
import numpy as np
from controller import TimingController, green_seconds
from policy import PolicyController
from traffic_features import APPROACHES
from orchestrator import green_to_ns_ew

SAT, START_LOSS, CLR, WIN = 0.5, 2, 12, 120
LANES = {"NS": ["SB", "NB"], "EW": ["WB", "EB"]}

def run(ctl, demand, minutes, seed, adaptive=True):
    rng = np.random.default_rng(seed); T = minutes * 60
    ns_ew = {"A": (30, 30), "B": (30, 30)}
    q = {a: 0.0 for a in APPROACHES}; cross = {a: [] for a in APPROACHES}
    area = arrivals = 0.0; clock = {"A": 0, "B": 0}; credit = {a: 0.0 for a in APPROACHES}
    cur = {"cycle_A": 90., "green1_frac_A": .5, "cycle_B": 90., "green1_frac_B": .5}
    for t in range(T):
        if adaptive and t > 0 and t % WIN == 0:
            counts = {a: sum(cross[a][-WIN:]) for a in APPROACHES}
            cmd = ctl.choose(counts, window_s=WIN, current=cur)
            if not cmd["fallback"]:
                cur = {k: cmd[k] for k in cur}
                for I in "AB":
                    g1, g2 = green_seconds(cur[f"cycle_{I}"], cur[f"green1_frac_{I}"], CLR)
                    ns_ew[I] = green_to_ns_ew(g1, g2, ctl.cfg["phase1_axis"][I])
        for a in APPROACHES:
            n = rng.poisson(demand(t, a) / WIN); q[a] += n; arrivals += n
        for I in "AB":
            ns, ew = ns_ew[I]; cyc = ns + ew + CLR; c = clock[I] % cyc; clock[I] += 1
            if c < ns:  axis, e = "NS", c
            elif c >= ns + CLR / 2 and c < ns + CLR / 2 + ew: axis, e = "EW", c - ns - CLR / 2
            else: axis = None
            for ax, ls in LANES.items():
                for d in ls:
                    a = f"{ax}_{I}_{d}"; served = 0
                    if ax == axis and e >= START_LOSS:
                        credit[a] += SAT; served = min(int(credit[a]), int(q[a])); credit[a] -= served
                        q[a] -= served
                    else: credit[a] = 0.0
                    cross[a].append(served)
        area += sum(q.values())
    return area / max(arrivals, 1)

def mk(f):  return lambda t, a: f(t, a)
SC = {
 "balanced":            lambda t, a: 10,
 "NS heavy, EW light":  lambda t, a: 18 if a.startswith("NS") else 5,
 "one busy lane only (7 cars/2min)": lambda t, a: 7 if a == "NS_A_SB" else 0,
 "SB heavy, NB light":  lambda t, a: 20 if a.endswith("SB") else 4,
 "rush hour shifts NS->EW": lambda t, a: (18 if a.startswith("NS") else 5) if t < 1200 else (5 if a.startswith("NS") else 18),
 "light random mix":    lambda t, a: [5, 13, 3, 8, 12, 4, 10, 2][APPROACHES.index(a)],
}

if __name__ == "__main__":
    old = TimingController("model.json"); new = PolicyController(); SEEDS = 20
    print(f"{'scenario':36s} {'fixed 30/30':>12s} {'old ML':>9s} {'policy':>9s}  policy vs fixed")
    for name, d in SC.items():
        r = {k: [] for k in ("fixed", "old", "new")}
        for s in range(SEEDS):
            r["fixed"].append(run(None, d, 40, s, adaptive=False))
            r["old"].append(run(old, d, 40, s))
            new.reset(); r["new"].append(run(new, d, 40, s))
        m = {k: np.mean(v) for k, v in r.items()}
        wins = np.mean(np.array(r["new"]) < np.array(r["fixed"]))
        print(f"{name:36s} {m['fixed']:10.1f}s {m['old']:8.1f}s {m['new']:8.1f}s  {100*(1-m['new']/m['fixed']):+.0f}% (better in {wins:.0%} of runs)")
